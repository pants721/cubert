use crate::faults::FaultFlags;

#[derive(Debug)]
pub enum Event {
    // Init events
    ImuReady,

    FaultDetected(FaultFlags),
    FaultCleared,
    SafeModeRequested,
    SafeModeRecoveryRequested,
}
