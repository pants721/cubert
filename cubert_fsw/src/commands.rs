use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

#[derive(Serialize, Deserialize, Debug, PartialEq, MaxSize, defmt::Format)]
pub enum Command {
    EnterSafeMode,
    RecoverSafeMode,
    ClearFaults(u32),
}

#[derive(Serialize, Deserialize, Debug, PartialEq, MaxSize, defmt::Format)]
pub struct CommandFrame {
    pub seq: u32,
    pub cmd: Command,
}

#[derive(
    Default, Serialize, Deserialize, Debug, Clone, Copy, PartialEq, MaxSize, defmt::Format,
)]
pub enum CmdStatus {
    #[default]
    None,
    Ok(u32),
    Rejected(u32),
}
