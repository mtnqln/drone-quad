#![no_std]
#![no_main]
use controle::{guard::Request, Mesures, Sortie, Vol};

#[no_mangle]
pub fn tick(kernel: &mut Vol<8000>, sample: &Mesures, pilot: Option<Request>) -> Sortie {
    kernel.pas(
        Mesures {
            rpm: None,
            aide_demandee: false,
            ..*sample
        },
        pilot,
        None,
    )
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop()
    }
}
