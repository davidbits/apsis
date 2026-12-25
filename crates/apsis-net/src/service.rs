//! The `Twin` gRPC service (ADR 0046): wire messages in, the session's inputs and watches out.

use crate::ingest::Health;
use crate::proto::twin_server::{Twin, TwinServer};
use crate::proto::{Drafted, Edit, Empty, Input, Outcome, Plan, Prediction, Sources};
use crate::session::{self, Drafts, Reply, Session};
use crate::wire;
use apsis_sim::{run, snapshot::digest};
use std::sync::Arc;
use tokio::sync::{mpsc, oneshot, watch};
use tokio_stream::{StreamExt, once, wrappers::WatchStream};
use tonic::codegen::BoxStream;
use tonic::{Request, Response, Status, Streaming};

/// One session's handles, cloned, and each ingestion's health under its transport's name.
pub struct Service {
    inputs: mpsc::Sender<(apsis_sim::twin::Input, Option<Reply>)>,
    estimate: watch::Receiver<Arc<(run::Plan, [u8; 32])>>,
    prediction: watch::Receiver<session::Parts>,
    drafts: Drafts,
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
        drafts: session.drafts.clone(),
        start: digest(&session.scenario.plan, &session.scenario.physics)
            .expect("a plan serialises"),
        sources,
    })
}

/// What wakes a draft's call.
enum Woken {
    Edit(Result<Edit, Status>),
    Drafted(Option<Arc<session::Drafted>>),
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

    type DraftStream = BoxStream<Drafted>;

    async fn draft(
        &self,
        request: Request<Streaming<Edit>>,
    ) -> Result<Response<Self::DraftStream>, Status> {
        // The response stream holds the handle: the draft goes with the call.
        let draft = self.drafts.open();
        let edits = request.into_inner().map(|e| Some(Woken::Edit(e))).chain(once(None));
        let answers = WatchStream::new(draft.drafted.clone())
            .map(|d| Some(Woken::Drafted(d)))
            .chain(once(None));
        let mut seen = session::Parts::default();
        let call =
            edits.merge(answers).take_while(Option::is_some).filter_map(
                move |woken| match woken? {
                    Woken::Edit(edit) => match edit.and_then(|e| Ok(wire::edit(&e)?)) {
                        Ok(edit) => {
                            draft.set(edit);
                            None
                        }
                        Err(status) => Some(Err(status)),
                    },
                    Woken::Drafted(d) => Some(wire::drafted(&mut seen, &*d?).map_err(Status::from)),
                },
            );
        Ok(Response::new(Box::pin(call)))
    }
}
