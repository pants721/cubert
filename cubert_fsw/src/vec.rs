use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize, MaxSize, defmt::Format)]
pub struct Vec3<T> {
    x: T,
    y: T,
    z: T,
}

impl<T> Vec3<T> {
    pub fn new(x: T, y: T, z: T) -> Vec3<T> {
        Vec3 {
            x, 
            y, 
            z,
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize, MaxSize, defmt::Format)]
pub struct Vec4<T> {
    w: T,
    x: T,
    y: T,
    z: T,
}

impl<T> Vec4<T> {
    pub fn new(w: T, x: T, y: T, z: T) -> Vec4<T> {
        Vec4 { w, x, y, z }
    }
}
