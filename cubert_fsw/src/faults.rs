use core::sync::atomic::{AtomicU32, Ordering};

use bitflags::bitflags;
use serde::{Serialize, Deserialize};

bitflags! {
    #[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq, Default)]
    #[serde(transparent)]
    pub struct FaultFlags: u32 {
        const OVERHEAT = 1 << 0;
        const UNDERTEMP = 1 << 1;
        const IMU_DROPOUT = 1 << 2;
        const IMU_INIT_FAIL = 1 << 3;
        const THERMISTOR_DROPOUT = 1 << 4;
    }
}

impl defmt::Format for FaultFlags {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "FaultFlags({=u32:#010b})", self.bits())
    }
}

static FLAGS: AtomicU32 = AtomicU32::new(0);

pub fn set(flags: FaultFlags) {
    FLAGS.fetch_or(flags.bits(), Ordering::Relaxed);
}

pub fn clear(flags: FaultFlags) {
    FLAGS.fetch_and(!flags.bits(), Ordering::Relaxed);
}

pub fn get() -> FaultFlags {
    FaultFlags::from_bits_truncate(FLAGS.load(Ordering::Relaxed))
}

pub fn any() -> bool {
    FLAGS.load(Ordering::Relaxed) != 0
}

pub fn is_set(flags: FaultFlags) -> bool {
    get().contains(flags)
}

pub fn is_any_set(flags: FaultFlags) -> bool {
    get().intersects(flags)
}
