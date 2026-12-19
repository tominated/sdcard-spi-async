//! Internal logging facade forwarding to `defmt` and/or `log` when enabled.

macro_rules! define_log_macro {
    ($internal:ident, $export:ident, $level:ident, $d:tt) => {
        #[allow(unused_macros)]
        macro_rules! $internal {
            ($d($d arg:tt)*) => {{
                #[cfg(feature = "defmt")]
                defmt::$level!($d($d arg)*);
                #[cfg(feature = "log")]
                log::$level!($d($d arg)*);
            }};
        }
        #[allow(unused_imports)]
        pub(crate) use $internal as $export;
    };
}

define_log_macro!(fmt_trace, trace, trace, $);
define_log_macro!(fmt_debug, debug, debug, $);
define_log_macro!(fmt_info, info, info, $);
define_log_macro!(fmt_warn, warn, warn, $);
