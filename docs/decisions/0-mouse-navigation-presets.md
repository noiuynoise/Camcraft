## Mouse navigation presets (Fusion, SolidWorks, ...) - no issue yet

**What was decided.** The viewport's mouse mapping is a preset chosen in
Settings › Mouse navigation: CamCraft (the mapping CamCraft always had,
the default), Fusion, Onshape, SolidWorks, Creo, Inventor, Blender and
Tinkercad. A preset is an ordered list of (button, keys, mode) bindings,
most specific first, plus a wheel direction and a zoom-drag direction. The
table, its types and the legend are ported from SolidCraft
(tangency-labs/solidcraft, MIT OR Apache-2.0, taken under MIT with its notice
in `assets/ui/LICENSES.md`: `crates/ui-egui/src/prefs.rs`,
`prefs/navigation.rs`); the legend widget is the pinned SolidCraft UI kit's
`settings_mouse_mapping`. The choice is kept in `view.json` as the preset id
(`navigation`), like the display mode, outside the project and the undo
history. In the Settings window (OK/Cancel/Apply over a snapshot) a pick
shows at once; Apply or OK writes `view.json`, Cancel puts the old preset
back, and Restore page defaults sets CamCraft.

**Why.** People come to CamCraft from a CAD program whose mouse their hands
already know. SolidCraft already has a reviewed table of these mappings,
written from public vendor documentation, and CamCraft already uses
SolidCraft's UI kit.

- **CamCraft's own mapping stays the default.** An old view file, and every
  existing viewport test, keeps middle orbits, right pans, and a left drag
  on empty space orbits. Changing the default (for example to Fusion) is a
  one-line change of `DEFAULT_NAVIGATION` and the first entry of
  `NAV_PRESETS`.
- **A left drag orbits under the CamCraft preset only.** The CAD presets
  leave the left button to picking, as those programs do. A left drag there
  past the click travel does nothing; Ctrl/Shift still box-select.
- **SolidWorks:** the right button stays off the camera (SolidCraft turns
  its "Right drag orbits" off for this preset) and the wheel rolls away to
  zoom out. **Creo:** a Ctrl+middle zoom drag zooms in on a drag down.
- **A latched nav tool** (the viewport bar's Orbit, Pan, Zoom) still owns
  the drag whatever the preset, and its zoom keeps up-zooms-in.
- **The viewport's hint line follows the preset.** It names one way to orbit
  and one to pan, each the binding with the fewest keys, so the line stays
  short; the Settings page lists every binding. The default's line is
  unchanged.
- **The trackpad and touch paths are unchanged.**

**Dropped.** The presets that need two-button chords (CATIA, NX, FreeCAD)
and the ones that drag with Alt+left (Maya, Alias, HFSS; Alt+click is the
one-segment edge pick here). SolidCraft's per-button overrides, middle
double-click fit, orbit-around-cursor, free orbit and mouse gestures. Each
can come later on the same table.

**Cost to change later.** Low: the table is one file (`nav_preset.rs`), the
shell reads it at three places (the press, the left-drag promote, the wheel
and the zoom drag), and the file key is a plain string.
