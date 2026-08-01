use postcard::experimental::max_size::MaxSize;
use serde::{Serialize, Deserialize};

#[derive(Serialize, Deserialize, Debug, PartialEq, MaxSize)]
pub enum Command {
    EnterSafeMode,
    ClearFaults(u32),
}
