//! The `Twin` gRPC service (ADR 0046): wire messages in, the session's inputs and watches out.

use crate::ingest::Health;
use crate::proto::twin_server::{Twin, TwinServer};
use crate::proto::{Empty, Input, Outcome, Plan, Prediction, Sources};
use crate::session::{self, Reply, Session};
use crate::wire;
use apsis_sim::{run, snapshot::digest};
use std::sync::Arc;
use tokio::sync::{mpsc, oneshot, watch};
use tokio_stream::{StreamExt, wrappers::WatchStream};
use tonic::codegen::BoxStream;
use tonic::{Request, Response, Status};

/// One session's handles, cloned, and each ingestion's health under its transport's name.
pub struct Service {
    inputs: mpsc::Sender<(apsis_sim::twin::Input, Option<Reply>)>,
    estimate: watch::Receiver<Arc<(run::Plan, [u8; 32])>>,
    prediction: watch::Receiver<session::Parts>,
    /// The starting plan's digest.
    start: [u8; 32],
    sources: Vec<(String, watch::Receiver<Health>)>,
}

/// The `Twin` service over `session`, with one `Source` per entry of `sources`, in order.
///
/// # Panics
/// If the starting plan does not serialise.
#[must_use]
pub fn server(
    session: &Session,
    sources: Vec<(String, watch::Receiver<Health>)>,
) -> TwinServer<Service> {
    TwinServer::new(Service {
        inputs: session.inputs.clone(),
        estimate: session.estimate.clone(),
        prediction: session.prediction.clone(),
        start: digest(&session.scenario.plan, &session.scenario.physics)
            .expect("a plan serialises"),
        sources,
    })
}

fn ended<E>(_: E) -> Status {
    Status::unavailable("the session has ended")
}

#[tonic::async_trait]
impl Twin for Service {
    async fn submit(&self, request: Request<Input>) -> Result<Response<Outcome>, Status> {
        let input = wire::input(request.get_ref())?;
        let (reply, answer) = oneshot::channel();
        self.inputs.send((input, Some(reply))).await.map_err(ended)?;
        Ok(Response::new(wire::outcome(answer.await.map_err(ended)?)))
    }

    async fn health(&self, _: Request<Empty>) -> Result<Response<Sources>, Status> {
        let sources =
            self.sources.iter().map(|(name, h)| wire::source(name, *h.borrow())).collect();
        Ok(Response::new(Sources { sources }))
    }

    type EstimatesStream = BoxStream<Plan>;

    async fn estimates(
        &self,
        _: Request<Empty>,
    ) -> Result<Response<Self::EstimatesStream>, Status> {
        let start = self.start;
        let plans =
            WatchStream::new(self.estimate.clone()).map(move |p| Ok(wire::plan(&p, &start)?));
        Ok(Response::new(Box::pin(plans)))
    }

    type PredictionsStream = BoxStream<Prediction>;

    async fn predictions(
        &self,
        _: Request<Empty>,
    ) -> Result<Response<Self::PredictionsStream>, Status> {
        let mut seen = session::Parts::default();
        let growing = WatchStream::new(self.prediction.clone())
            .filter_map(move |p| Some(wire::unsent(&mut seen, &p)?.map_err(Status::from)));
        Ok(Response::new(Box::pin(growing)))
    }
}
