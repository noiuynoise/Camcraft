//! TEMP SHIM (uncommitted, replaced by the steered-motion-api merge).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SteeredEntry {
    #[default]
    Helix,
    Plunge,
}
