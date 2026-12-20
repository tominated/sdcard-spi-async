//! Internal logging facade forwarding to `defmt` when enabled.

#[cfg(feature = "defmt")]
pub(crate) use defmt::{debug, info, trace, warn};

#[cfg(not(feature = "defmt"))]
#[allow(unused_macros)]
macro_rules! noop {
    ($fmt:literal $(, $arg:expr)* $(,)?) => {
        if false {
            let _ = ($($arg,)*);
        }
    };
}

#[cfg(not(feature = "defmt"))]
#[allow(unused_imports)]
pub(crate) use {noop as debug, noop as info, noop as trace, noop as warn};
