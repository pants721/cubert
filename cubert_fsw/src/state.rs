use postcard::experimental::max_size::MaxSize;
use serde::{Serialize, Deserialize};

use crate::{events::Event, faults};

#[repr(u8)]
#[derive(Clone, Copy, Serialize, Deserialize, Debug, PartialEq, MaxSize)]
pub enum State {
    Boot = 0,
    Nominal = 1,
    SafeMode = 2,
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
            (State::Nominal, Event::SafeModeRequested) => {
                defmt::info!("Nominal -> SafeMode (commanded)");
                State::SafeMode
            }
            (State::SafeMode, Event::SafeModeRecoveryRequested) => {
                defmt::info!("SafeMode -> Nominal (commanded)");
                State::Nominal
            }
            (state, _) => *state,
        }
    }
}
