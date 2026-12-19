//! Internal logging facade forwarding to `defmt` and/or `log` when enabled.

#[allow(unused_macros)]
macro_rules! fmt_trace {
    ($($arg:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::trace!($($arg)*);
        #[cfg(feature = "log")]
        log::trace!($($arg)*);
    }};
}

#[allow(unused_macros)]
macro_rules! fmt_debug {
    ($($arg:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::debug!($($arg)*);
        #[cfg(feature = "log")]
        log::debug!($($arg)*);
    }};
}

#[allow(unused_macros)]
macro_rules! fmt_info {
    ($($arg:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::info!($($arg)*);
        #[cfg(feature = "log")]
        log::info!($($arg)*);
    }};
}

#[allow(unused_macros)]
macro_rules! fmt_warn {
    ($($arg:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::warn!($($arg)*);
        #[cfg(feature = "log")]
        log::warn!($($arg)*);
    }};
}

#[allow(unused_macros)]
macro_rules! fmt_error {
    ($($arg:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::error!($($arg)*);
        #[cfg(feature = "log")]
        log::error!($($arg)*);
    }};
}

#[allow(unused_imports)]
pub(crate) use fmt_debug as debug;
#[allow(unused_imports)]
pub(crate) use fmt_error as error;
#[allow(unused_imports)]
pub(crate) use fmt_info as info;
#[allow(unused_imports)]
pub(crate) use fmt_trace as trace;
#[allow(unused_imports)]
pub(crate) use fmt_warn as warn;
