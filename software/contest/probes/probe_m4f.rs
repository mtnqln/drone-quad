//! Bare-metal Cortex-M4F (`thumbv7em-none-eabihf`) tick probes for cycle & size comparison.
#![no_std]
#![no_main]

use contest::{
    classic::{ClassicLaw, ClassicParams},
    indi::{DronePrior, IndiAdaptLaw, IndiLaw, IndiParams},
    present::{predictor_gains, present, PresentLaw, TunedCascadeLaw},
    shell::Shell,
};
use controle::{guard::Request, Mesures, Sortie, Vol};

#[no_mangle]
pub fn tick_vol_present(kernel: &mut Vol<8000>, sample: &Mesures, pilot: Option<Request>) -> Sortie {
    kernel.pas(
        Mesures {
            aide_demandee: false,
            ..*sample
        },
        pilot,
        None,
    )
}

#[no_mangle]
pub fn tick_present(
    kernel: &mut Shell<8000, PresentLaw>,
    sample: &Mesures,
    pilot: Option<Request>,
) -> Sortie {
    kernel.pas(
        Mesures {
            aide_demandee: false,
            ..*sample
        },
        pilot,
        None,
    )
}

#[no_mangle]
pub fn tick_predictor(
    kernel: &mut Shell<8000, TunedCascadeLaw>,
    sample: &Mesures,
    pilot: Option<Request>,
) -> Sortie {
    kernel.pas(
        Mesures {
            aide_demandee: false,
            ..*sample
        },
        pilot,
        None,
    )
}

#[no_mangle]
pub fn tick_stick(
    kernel: &mut Shell<8000, TunedCascadeLaw<true>>,
    sample: &Mesures,
    pilot: Option<Request>,
) -> Sortie {
    kernel.pas(
        Mesures {
            aide_demandee: false,
            ..*sample
        },
        pilot,
        None,
    )
}

#[no_mangle]
pub fn tick_classic(
    kernel: &mut Shell<8000, ClassicLaw>,
    sample: &Mesures,
    pilot: Option<Request>,
) -> Sortie {
    kernel.pas(
        Mesures {
            aide_demandee: false,
            ..*sample
        },
        pilot,
        None,
    )
}

#[no_mangle]
pub fn tick_indi(
    kernel: &mut Shell<8000, IndiLaw>,
    sample: &Mesures,
    pilot: Option<Request>,
) -> Sortie {
    kernel.pas(
        Mesures {
            aide_demandee: false,
            ..*sample
        },
        pilot,
        None,
    )
}

#[no_mangle]
pub fn tick_indi_adapt(
    kernel: &mut Shell<8000, IndiAdaptLaw>,
    sample: &Mesures,
    pilot: Option<Request>,
) -> Sortie {
    kernel.pas(
        Mesures {
            aide_demandee: false,
            ..*sample
        },
        pilot,
        None,
    )
}

// Keep constructors referenced so the probe verifies zero-alloc `no_std` buildability.
#[no_mangle]
pub fn init_unused(prior: DronePrior) -> (PresentLaw, TunedCascadeLaw, ClassicLaw, IndiLaw, IndiAdaptLaw) {
    (
        present(),
        predictor_gains(),
        ClassicLaw::new(ClassicParams::DEFAULT),
        IndiLaw::new(prior, IndiParams::DEFAULT),
        IndiAdaptLaw::new(prior, IndiParams::DEFAULT_ADAPT),
    )
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop()
    }
}
