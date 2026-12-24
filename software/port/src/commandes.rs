use controle::guard::Request;
pub(crate) enum Action {
    Aide(Request),
    Retrait,
    Version,
}
pub(crate) const CAPACITES: &[u8] = &[super::VERSION, 1, 2, 3];
pub(crate) trait Lecture {
    fn lire(k: u8, d: &[u8]) -> Option<Action>;
}
pub(crate) struct Catalogue;
impl Lecture for Catalogue {
    fn lire(k: u8, d: &[u8]) -> Option<Action> {
        match (k, d) {
            (1, d) if d.len() == 16 => {
                let mut v = [0.; 4];
                for (x, b) in v.iter_mut().zip(d.as_chunks::<4>().0) {
                    *x = f32::from_le_bytes(*b);
                    if !x.is_finite() {
                        return None;
                    }
                }
                let [x, y, z, throttle] = v;
                if !(0.0..=1.0).contains(&throttle) {
                    return None;
                }
                Some(Action::Aide(Request {
                    axes: [x, y, z],
                    throttle,
                    enabled: true,
                    age_us: 0,
                }))
            }
            (2, []) => Some(Action::Retrait),
            (3, []) => Some(Action::Version),
            #[cfg(test)]
            (250, []) => Some(Action::Version),
            _ => None,
        }
    }
}
#[test]
fn extension() {
    assert!(matches!(Catalogue::lire(250, &[]), Some(Action::Version)))
}
