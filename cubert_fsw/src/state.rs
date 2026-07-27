use crate::{event::Event, faults};

#[derive(Clone, Copy)]
pub enum State {
    Boot,
    Nominal,
    SafeMode,
}

impl State {
    pub fn transition(&self, event: Event) -> State {
        match (self, event) {
            (State::Boot, Event::ImuReady) => {
                defmt::info!("Boot -> Nominal");
                State::Nominal
            }
            (State::Nominal, Event::FaultDetected(f)) => {
                defmt::warn!("Nominal -> SafeMode (fault: {})", f);
                State::SafeMode
            }
            (State::SafeMode, Event::FaultCleared) => {
                if faults::any() {
                    State::SafeMode
                } else {
                    defmt::info!("SafeMode -> Nominal");
                    State::Nominal
                }
            }
            (state, _) => *state,
        }
    }
}
