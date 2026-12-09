//! The one way a small confirm prompt is drawn (#5958): SolidCraft's kit
//! `Confirm` (its modal window frame, title row, close button and footer)
//! with only CamCraft's message inside. The prompts (`unsaved_prompt`,
//! `overwrite_prompt`, `step_units_prompt`, `dxf_units_dialog`) answer through
//! the command queue; this helper only turns the kit's answer into one value.
//! Escape and the close button are Cancel. Enter answers nothing: each
//! prompt asks for a decision, and a decision prompt has no default answer
//! (UI owner decision of 8 Dec 2026, #6176), so only a click answers it.
//! Only the topmost prompt takes keys (`Prompt`, `takes_keys`); a buried one
//! ignores them.
//!
//! Provenance: our own glue over the kit's public `Confirm`; no vendor material.

use egui::{Id, Ui};
use crate::state::State;
use solidcraft_ui_kit::{Action, Confirm, Tone};

/// The three answers of a prompt: the primary (rightmost), the secondary
/// left action and Cancel. None of them is Enter's.
pub(crate) struct Labels<'a> {
    pub ok: &'a str,
    pub left: &'a str,
    pub cancel: &'a str,
}

/// The kit prompts, in the order the shell draws them: the last active one
/// is on top.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Prompt {
    StepUnits,
    DxfUnits,
    Overwrite,
    Unsaved,
}

const ORDER: [Prompt; 4] = [Prompt::StepUnits, Prompt::DxfUnits, Prompt::Overwrite, Prompt::Unsaved];

fn active(state: &State, p: Prompt) -> bool {
    match p {
        Prompt::StepUnits => state.step_units_ask.is_some(),
        Prompt::DxfUnits => state.dxf_units_prompt.is_some(),
        Prompt::Overwrite => state.save_guard.held.is_some(),
        Prompt::Unsaved => state.unsaved_prompt.is_some(),
    }
}

/// True when `me` is the topmost active prompt: only that one takes keys.
pub(crate) fn takes_keys(state: &State, me: Prompt) -> bool {
    ORDER.iter().rev().find(|p| active(state, **p)).is_none_or(|top| *top == me)
}

/// Draw a modal prompt. Returns the answer of this frame: `Ok`, `Apply`
/// (the left action) or `Cancel` (Cancel, Escape or the close button), or
/// `None` while the prompt waits.
pub(crate) fn ask(
    ctx: &egui::Context,
    id: Id,
    (icon, title, tone): (&str, &str, Tone),
    labels: &Labels<'_>,
    keys: bool,
    message: impl FnOnce(&mut Ui),
) -> Option<Action> {
    super::icons::ensure_kit_icons();
    // A buried prompt sees no key events: they stay for the prompt on top.
    let held = if keys {
        Vec::new()
    } else {
        ctx.input_mut(|i| {
            let (kept, taken) = std::mem::take(&mut i.events)
                .into_iter()
                .partition(|e| !matches!(e, egui::Event::Key { .. } | egui::Event::Text(_)));
            i.events = kept;
            taken
        })
    };
    let enter_pressed = ctx.input(|i| i.key_pressed(egui::Key::Enter));
    let (closed, action) = Confirm::new(id, icon, title)
        .tone(tone)
        .actions(labels.ok, labels.cancel, Some(labels.left))
        .secondary_left()
        .show(ctx, true, message);
    if !held.is_empty() {
        ctx.input_mut(|i| i.events.extend(held));
    }
    // No default answer: the kit's Enter answer is dropped, a click is not.
    let action = if keys && enter_pressed && action == Action::Ok { Action::None } else { action };
    if !keys {
        return None;
    }
    match action {
        Action::None if closed => Some(Action::Cancel),
        Action::None => None,
        other => Some(other),
    }
}

/// One wrapped line of a prompt's message: the kit window has a fixed
/// width, so a long sentence wraps and is never cut off.
pub(crate) fn message(ui: &mut Ui, text: impl Into<String>) {
    ui.add(egui::Label::new(text.into()).wrap());
}
