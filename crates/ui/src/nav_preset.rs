//! Mouse navigation presets: which mouse button, with which keys held,
//! orbits, pans or zooms the viewport, so a person coming from another CAD
//! program keeps the hands they have (Fusion, SolidWorks, Inventor, ...).
//! A preset is an ordered list of bindings, most specific first: the first
//! one whose button is pressed with all its keys held decides the drag. The
//! drag keeps that mode until its button is released (the shell latches it
//! at the press), so letting go of Shift partway through a Shift+middle
//! orbit does not turn the rest into a pan.
//!
//! CamCraft's own mapping (middle orbits, right pans, a left drag on empty
//! space bends into an orbit) is a preset like the others and the default,
//! so a view file without a choice keeps the hands it always had.
//!
//! Provenance: ported from SolidCraft (tangency-labs/solidcraft, MIT OR
//! Apache-2.0, taken under MIT: assets/ui/LICENSES.md), `crates/ui-egui/src/prefs.rs` (`NavButton`, `NavKeys`,
//! `NavBinding`, `NavPreset`, `NAV_PRESETS`, `nav_preset`), whose table is
//! written from the public navigation documentation of each product. The
//! presets that need two-button chords (CATIA, NX, FreeCAD) or Alt+left
//! (Maya, Alias, HFSS; Alt+click is an edge pick here) are not ported. No
//! HSMWorks material.

use egui::Modifiers;

use crate::state::DragMode;

/// A mouse button that can drag the camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NavButton {
    Left,
    Middle,
    Right,
}

impl NavButton {
    /// The name the legend shows.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            NavButton::Left => "Left",
            NavButton::Middle => "Middle",
            NavButton::Right => "Right",
        }
    }
}

/// Modifier keys a binding needs held (others may be held too).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct NavKeys {
    pub shift: bool,
    pub ctrl: bool,
    pub alt: bool,
}

impl NavKeys {
    pub const NONE: NavKeys = NavKeys { shift: false, ctrl: false, alt: false };
    pub const SHIFT: NavKeys = NavKeys { shift: true, ctrl: false, alt: false };
    pub const CTRL: NavKeys = NavKeys { shift: false, ctrl: true, alt: false };
    pub const SHIFT_CTRL: NavKeys = NavKeys { shift: true, ctrl: true, alt: false };

    /// How many keys the binding needs.
    fn count(self) -> u8 {
        u8::from(self.shift) + u8::from(self.ctrl) + u8::from(self.alt)
    }

    /// All of these keys are held (Ctrl is Cmd on macOS).
    #[must_use]
    pub fn held(self, m: Modifiers) -> bool {
        (!self.shift || m.shift) && (!self.ctrl || m.ctrl || m.command) && (!self.alt || m.alt)
    }
}

/// One camera binding: dragging `button` with `keys` held does `mode`.
#[derive(Clone, Copy, Debug)]
pub struct NavBinding {
    pub button: NavButton,
    pub keys: NavKeys,
    pub mode: DragMode,
}

const fn bind(button: NavButton, keys: NavKeys, mode: DragMode) -> NavBinding {
    NavBinding { button, keys, mode }
}

/// A mouse mapping: its bindings, most specific first.
#[derive(Debug)]
pub struct NavPreset {
    /// The id the view file keeps.
    pub id: &'static str,
    /// The name in the Settings list.
    pub label: &'static str,
    /// What the mouse does, one line, for the Settings row.
    pub help: &'static str,
    /// The wheel turns the other way: rolling it away from you zooms out.
    pub reverse_zoom: bool,
    /// A zoom drag zooms in when the pointer moves down, not up.
    pub reverse_drag_zoom: bool,
    /// A left drag on empty space bends into an orbit past the click
    /// travel (CamCraft's own mapping). Off: a left drag only picks.
    pub left_drag_orbits: bool,
    pub bindings: &'static [NavBinding],
}

impl NavPreset {
    /// What dragging `button` with `mods` held does, if anything.
    #[must_use]
    pub fn mode(&self, button: NavButton, mods: Modifiers) -> Option<DragMode> {
        self.bindings.iter().find(|b| b.button == button && b.keys.held(mods)).map(|b| b.mode)
    }

    /// The drag that a press starts, by the button and the keys held at the
    /// press; the drag keeps that mode until its button is released. `None`
    /// for a button that the preset leaves off the camera. The right button
    /// wins when both go down in one frame.
    #[must_use]
    pub fn pressed(&self, middle: bool, right: bool, mods: Modifiers) -> Option<DragMode> {
        let on = |down: bool, button| if down { self.mode(button, mods) } else { None };
        on(right, NavButton::Right).or_else(|| on(middle, NavButton::Middle))
    }

    /// The sign of one wheel notch: positive zooms in on a roll away.
    #[must_use]
    pub const fn wheel_sign(&self) -> f32 {
        if self.reverse_zoom { -1.0 } else { 1.0 }
    }

    /// The sign of a zoom drag: positive zooms in on a drag up.
    #[must_use]
    pub const fn drag_zoom_sign(&self) -> f32 {
        if self.reverse_drag_zoom { -1.0 } else { 1.0 }
    }

    /// The viewport's hint line: what orbits and what pans under this
    /// preset, each by its binding with the fewest keys (the Settings page
    /// lists them all), then the wheel.
    #[must_use]
    pub fn hint_line(&self) -> String {
        let way = |mode: DragMode, word: &str| {
            let b = self.bindings.iter().filter(|b| b.mode == mode).min_by_key(|b| b.keys.count())?;
            let mut keys = String::new();
            for (held, name) in [(b.keys.ctrl, "Ctrl+"), (b.keys.shift, "Shift+"), (b.keys.alt, "Alt+")] {
                if held {
                    keys.push_str(name);
                }
            }
            Some(format!("{keys}{} {word}", b.button.label().to_lowercase()))
        };
        let left = if self.left_drag_orbits { "left pick/orbit" } else { "left pick" };
        let wheel = if self.reverse_zoom { "wheel zoom (reversed)" } else { "wheel zoom" };
        let mut parts = vec![left.to_owned()];
        parts.extend(way(DragMode::Orbit, "orbit"));
        parts.extend(way(DragMode::Pan, "pan"));
        parts.extend([wheel.to_owned(), "F fit".to_owned()]);
        format!("Mouse: {}", parts.join(" · "))
    }

    /// The legend of the Settings section: each binding as its keys and
    /// button, then the wheel and the left click.
    #[must_use]
    pub fn mapping_rows(&self) -> Vec<(Vec<String>, String)> {
        let action = |mode: DragMode| match mode {
            DragMode::Orbit => "Orbit",
            DragMode::Pan => "Pan",
            DragMode::Zoom => "Zoom",
        };
        let mut rows: Vec<(Vec<String>, String)> = self
            .bindings
            .iter()
            .map(|b| {
                let mut keys = Vec::new();
                if b.keys.shift {
                    keys.push("Shift".to_owned());
                }
                if b.keys.ctrl {
                    keys.push("Ctrl/Cmd".to_owned());
                }
                if b.keys.alt {
                    keys.push("Alt/Option".to_owned());
                }
                keys.push(format!("{} drag", b.button.label()));
                (keys, action(b.mode).to_owned())
            })
            .collect();
        if self.left_drag_orbits {
            rows.push((vec!["Left drag".to_owned()], "Orbit".to_owned()));
        }
        let wheel = if self.reverse_zoom { "Roll back to zoom in" } else { "Zoom toward the cursor" };
        rows.push((vec!["Wheel".to_owned()], wheel.to_owned()));
        rows.push((vec!["Left click".to_owned()], "Select".to_owned()));
        rows
    }
}

use DragMode::{Orbit, Pan, Zoom};
use NavButton::{Middle, Right};

/// CamCraft's own mapping, the default.
pub const CAMCRAFT: NavPreset = NavPreset {
    id: camcraft_app::view::DEFAULT_NAVIGATION,
    label: "CamCraft",
    help: "Middle drag orbits, right drag pans, a left drag on empty space orbits",
    reverse_zoom: false,
    reverse_drag_zoom: false,
    left_drag_orbits: true,
    bindings: &[bind(Middle, NavKeys::NONE, Orbit), bind(Right, NavKeys::NONE, Pan)],
};

/// The mouse mappings, in list order. The first is the default.
pub const NAV_PRESETS: &[NavPreset] = &[
    CAMCRAFT,
    NavPreset {
        id: "fusion",
        label: "Fusion",
        help: "Middle drag pans, Shift+middle orbits, Ctrl+Shift+middle zooms, right drag orbits",
        reverse_zoom: false,
        reverse_drag_zoom: false,
        left_drag_orbits: false,
        bindings: &[
            bind(Middle, NavKeys::SHIFT_CTRL, Zoom),
            bind(Middle, NavKeys::SHIFT, Orbit),
            bind(Middle, NavKeys::NONE, Pan),
            bind(Right, NavKeys::NONE, Orbit),
        ],
    },
    // Public navigation documentation; no product code or assets are used.
    // https://cad.onshape.com/help/Content/View/view_navigation_and_the_view_cube.htm
    NavPreset {
        id: "right-drag-orbit",
        label: "Onshape",
        help: "Right drag orbits, middle drag or Ctrl/Cmd+right drag pans",
        reverse_zoom: false,
        reverse_drag_zoom: false,
        left_drag_orbits: false,
        bindings: &[bind(Right, NavKeys::CTRL, Pan), bind(Right, NavKeys::NONE, Orbit), bind(Middle, NavKeys::NONE, Pan)],
    },
    // The right button stays off the camera (SolidCraft's "Right drag
    // orbits" is off for this preset); the wheel rolls away to zoom out.
    NavPreset {
        id: "solidworks",
        label: "SolidWorks",
        help: "Middle drag orbits, Ctrl+middle pans, Shift+middle zooms; roll the wheel back to zoom in",
        reverse_zoom: true,
        reverse_drag_zoom: false,
        left_drag_orbits: false,
        bindings: &[bind(Middle, NavKeys::CTRL, Pan), bind(Middle, NavKeys::SHIFT, Zoom), bind(Middle, NavKeys::NONE, Orbit)],
    },
    // Public Creo Parametric dynamic-viewing bindings; no product code or assets are used.
    // https://support.ptc.com/help/creo/creo_pma/r12/usascii/fundamentals/fundamentals/About_Dynamic_Viewing.html
    NavPreset {
        id: "creo",
        label: "Creo",
        help: "Middle drag orbits, Shift+middle pans, Ctrl+middle drag zooms (down to zoom in)",
        reverse_zoom: false,
        reverse_drag_zoom: true,
        left_drag_orbits: false,
        bindings: &[bind(Middle, NavKeys::CTRL, Zoom), bind(Middle, NavKeys::SHIFT, Pan), bind(Middle, NavKeys::NONE, Orbit)],
    },
    NavPreset {
        id: "inventor",
        label: "Inventor",
        help: "Middle drag pans, Shift+middle orbits, Ctrl+middle zooms, right drag orbits",
        reverse_zoom: false,
        reverse_drag_zoom: false,
        left_drag_orbits: false,
        bindings: &[
            bind(Middle, NavKeys::SHIFT, Orbit),
            bind(Middle, NavKeys::CTRL, Zoom),
            bind(Middle, NavKeys::NONE, Pan),
            bind(Right, NavKeys::NONE, Orbit),
        ],
    },
    NavPreset {
        id: "blender",
        label: "Blender",
        help: "Middle drag orbits, Shift+middle pans, Ctrl+middle zooms",
        reverse_zoom: false,
        reverse_drag_zoom: false,
        left_drag_orbits: false,
        bindings: &[bind(Middle, NavKeys::SHIFT, Pan), bind(Middle, NavKeys::CTRL, Zoom), bind(Middle, NavKeys::NONE, Orbit)],
    },
    NavPreset {
        id: "tinkercad",
        label: "Tinkercad",
        help: "Right drag orbits, middle or Shift+right drag pans",
        reverse_zoom: false,
        reverse_drag_zoom: false,
        left_drag_orbits: false,
        bindings: &[bind(Right, NavKeys::SHIFT, Pan), bind(Right, NavKeys::NONE, Orbit), bind(Middle, NavKeys::NONE, Pan)],
    },
];

/// The preset with this id; CamCraft's own for an unknown one (a newer
/// build's file, a hand edit).
#[must_use]
pub fn nav_preset(id: &str) -> &'static NavPreset {
    NAV_PRESETS.iter().find(|p| p.id == id).unwrap_or(&CAMCRAFT)
}
