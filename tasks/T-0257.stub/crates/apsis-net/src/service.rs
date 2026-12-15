//! Stub of the `Twin` gRPC service for T-0256's tests (ADR 0046's T-0255 amendment); T-0257 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::ingest::Health;
use crate::proto::twin_server::{Twin, TwinServer};
use crate::proto::{Empty, Input, Outcome, Plan, Prediction, Sources};
use crate::session::{self, Reply, Session};
use apsis_sim::run;
use std::sync::Arc;
use tokio::sync::{mpsc, watch};
use tonic::codegen::BoxStream;
use tonic::{Request, Response, Status};

/// One session's handles, cloned, and each ingestion's health under its transport's name.
pub struct Service {
    inputs: mpsc::Sender<(apsis_sim::twin::Input, Option<Reply>)>,
    estimate: watch::Receiver<Arc<(run::Plan, [u8; 32])>>,
    prediction: watch::Receiver<Option<Arc<session::Prediction>>>,
    sources: Vec<(String, watch::Receiver<Health>)>,
}

/// The `Twin` service over `session`, with one `Source` per entry of `sources`, in order.
#[must_use]
pub fn server(
    session: &Session,
    sources: Vec<(String, watch::Receiver<Health>)>,
) -> TwinServer<Service> {
    unimplemented!()
}

#[tonic::async_trait]
impl Twin for Service {
    async fn submit(&self, request: Request<Input>) -> Result<Response<Outcome>, Status> {
        unimplemented!()
    }

    async fn health(&self, request: Request<Empty>) -> Result<Response<Sources>, Status> {
        unimplemented!()
    }

    type EstimatesStream = BoxStream<Plan>;

    async fn estimates(
        &self,
        request: Request<Empty>,
    ) -> Result<Response<Self::EstimatesStream>, Status> {
        unimplemented!()
    }

    type PredictionsStream = BoxStream<Prediction>;

    async fn predictions(
        &self,
        request: Request<Empty>,
    ) -> Result<Response<Self::PredictionsStream>, Status> {
        unimplemented!()
    }
}
