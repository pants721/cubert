use crate::faults::FaultFlags;

pub enum Event {
    FaultDetected(FaultFlags),
}
