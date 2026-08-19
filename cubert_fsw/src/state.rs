use postcard::experimental::max_size::MaxSize;
use serde::{Serialize, Deserialize};
use strum::AsRefStr;

use crate::{events::Event, faults};

#[repr(u8)]
#[derive(Clone, Copy, Serialize, Deserialize, Debug, PartialEq, MaxSize, AsRefStr)]
pub enum State {
    Boot = 0,
    Nominal = 1,
    SafeMode = 2,
}

impl State {
    pub fn transition(&self, event: Event) -> State {
        let event_name = event.as_ref();

        let next = match (self, &event) {
            (State::Boot, Event::ImuReady) => State::Nominal,
            (State::Nominal, Event::FaultDetected(_)) => State::SafeMode,
            (State::SafeMode, Event::FaultCleared) => {
                if faults::any() {
                    State::SafeMode
                } else {
                    State::Nominal
                }
            }
            (State::Nominal, Event::SafeModeRequested) => State::SafeMode,
            (State::SafeMode, Event::SafeModeRecoveryRequested) => State::Nominal,
            (state, _) => *state,
        };

        if next != *self {
            if next == State::SafeMode {
                defmt::warn!("{} -> {} ({})", self.as_ref(), next.as_ref(), event_name);
            } else {
                defmt::info!("{} -> {} ({})", self.as_ref(), next.as_ref(), event_name);
            }
        }

        next
    }
}
