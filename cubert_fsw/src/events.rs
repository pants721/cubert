use strum::AsRefStr;

use crate::faults::FaultFlags;

#[derive(Debug, AsRefStr)]
pub enum Event {
    // Init events
    ImuReady,

    FaultDetected(FaultFlags),
    FaultCleared,
    SafeModeRequested,
    SafeModeRecoveryRequested,
}
