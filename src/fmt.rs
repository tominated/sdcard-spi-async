//! Internal logging facade forwarding to `defmt` and/or `log` when enabled.

#[allow(unused_macros)]
macro_rules! fmt_trace {
    ($fmt:literal $(, $arg:expr)* $(,)?) => {{
        #[cfg(feature = "defmt")]
        defmt::trace!($fmt $(, $arg)*);
        #[cfg(feature = "log")]
        log::trace!($fmt $(, $arg)*);
        #[cfg(not(any(feature = "defmt", feature = "log")))]
        if false {
            let _ = ($($arg,)*);
        }
    }};
}

#[allow(unused_macros)]
macro_rules! fmt_debug {
    ($fmt:literal $(, $arg:expr)* $(,)?) => {{
        #[cfg(feature = "defmt")]
        defmt::debug!($fmt $(, $arg)*);
        #[cfg(feature = "log")]
        log::debug!($fmt $(, $arg)*);
        #[cfg(not(any(feature = "defmt", feature = "log")))]
        if false {
            let _ = ($($arg,)*);
        }
    }};
}

#[allow(unused_macros)]
macro_rules! fmt_info {
    ($fmt:literal $(, $arg:expr)* $(,)?) => {{
        #[cfg(feature = "defmt")]
        defmt::info!($fmt $(, $arg)*);
        #[cfg(feature = "log")]
        log::info!($fmt $(, $arg)*);
        #[cfg(not(any(feature = "defmt", feature = "log")))]
        if false {
            let _ = ($($arg,)*);
        }
    }};
}

#[allow(unused_macros)]
macro_rules! fmt_warn {
    ($fmt:literal $(, $arg:expr)* $(,)?) => {{
        #[cfg(feature = "defmt")]
        defmt::warn!($fmt $(, $arg)*);
        #[cfg(feature = "log")]
        log::warn!($fmt $(, $arg)*);
        #[cfg(not(any(feature = "defmt", feature = "log")))]
        if false {
            let _ = ($($arg,)*);
        }
    }};
}

#[allow(unused_imports)]
pub(crate) use fmt_debug as debug;
#[allow(unused_imports)]
pub(crate) use fmt_info as info;
#[allow(unused_imports)]
pub(crate) use fmt_trace as trace;
#[allow(unused_imports)]
pub(crate) use fmt_warn as warn;
