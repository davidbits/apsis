//! The commands and their keys: one table for the keyboard and for the palette (ADR 0059 item 6).
use eframe::egui::{Context, Event, FocusDirection, Key, Modifiers};

/// What a key, a button or the palette asks for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Command {
    PlayPause,
    Reverse,
    /// The asked rate times this.
    Faster(f64),
    /// The asked rate divided by this.
    Slower(f64),
    /// To the event before, or the run's start.
    EventBack,
    /// To the event after, or the run's end.
    EventOn,
    SampleBack,
    SampleOn,
    RunStart,
    RunEnd,
    /// The camera goes on to the next object.
    Follow,
    /// Multiplies the timeline's length, about the cursor.
    Zoom(f64),
    /// Moves the timeline by this much of its length.
    Pan(f64),
    /// The timeline shows the whole run.
    Whole,
    /// Shows or hides the object tree.
    Objects,
    /// Shows or hides the inspector.
    Inspector,
    /// Shows or hides the ground map.
    Map,
    /// Shows or hides the margin board.
    Margins,
    /// Shows or hides the alert list.
    Alerts,
    /// To the start of a session's latest plan.
    Now,
    /// Opens another viewport, like the one in use.
    Viewport,
    /// Closes the viewport in use.
    CloseViewport,
    /// Uses the next viewport.
    NextViewport,
    /// Shows or hides, in the viewport in use, the vectors, the lines of sight and the shadow arcs.
    Vectors,
    Access,
    Shadows,
    /// Every trajectory in the viewport in use.
    LookAtAll,
    /// Opens the palette on objects and events.
    GoTo,
    /// Opens the palette on everything.
    Palette,
}

/// A command as the palette lists it.
pub struct Binding {
    pub command: Command,
    pub name: &'static str,
    /// `None` for one that only the palette and the menus have.
    key: Option<Key>,
    shift: bool,
    /// The key as its cap has it.
    pub shown: &'static str,
    /// Whether it goes on while the key is held.
    repeats: bool,
}

const fn key(command: Command, name: &'static str, key: Key, shown: &'static str) -> Binding {
    Binding { command, name, key: Some(key), shift: false, shown, repeats: true }
}

const fn once(command: Command, name: &'static str, key: Key, shown: &'static str) -> Binding {
    Binding { command, name, key: Some(key), shift: false, shown, repeats: false }
}

const fn shift(command: Command, name: &'static str, key: Key, shown: &'static str) -> Binding {
    Binding { command, name, key: Some(key), shift: true, shown, repeats: true }
}

const fn keyless(command: Command, name: &'static str) -> Binding {
    Binding { command, name, key: None, shift: false, shown: "", repeats: false }
}

/// Every command. The palette's own key is taken with Ctrl, also while text is typed.
pub const BINDINGS: [Binding; 33] = [
    once(Command::PlayPause, "Play or pause", Key::Space, "Space"),
    once(Command::Reverse, "Reverse the direction of time", Key::J, "J"),
    key(Command::Faster(10.0), "Rate 10x faster", Key::L, "L"),
    key(Command::Slower(10.0), "Rate 10x slower", Key::K, "K"),
    shift(Command::Faster(2.0), "Rate 2x faster", Key::L, "Shift+L"),
    shift(Command::Slower(2.0), "Rate 2x slower", Key::K, "Shift+K"),
    key(Command::EventOn, "Next event", Key::CloseBracket, "]"),
    key(Command::EventBack, "Previous event", Key::OpenBracket, "["),
    key(Command::SampleOn, "Next sample", Key::Period, "."),
    key(Command::SampleBack, "Previous sample", Key::Comma, ","),
    once(Command::RunStart, "Start of the run", Key::Home, "Home"),
    once(Command::RunEnd, "End of the run", Key::End, "End"),
    once(Command::Now, "Now: the last estimate", Key::N, "N"),
    once(Command::GoTo, "Go to an object or event", Key::G, "G"),
    once(Command::Follow, "Look at the next object", Key::F, "F"),
    key(Command::Zoom(0.5), "Timeline: zoom in", Key::Plus, "+"),
    key(Command::Zoom(2.0), "Timeline: zoom out", Key::Minus, "-"),
    key(Command::Pan(-0.25), "Timeline: earlier", Key::ArrowLeft, "Left"),
    key(Command::Pan(0.25), "Timeline: later", Key::ArrowRight, "Right"),
    once(Command::Whole, "Timeline: whole run", Key::Num0, "0"),
    once(Command::Objects, "Show or hide the objects", Key::O, "O"),
    once(Command::Inspector, "Show or hide the inspector", Key::I, "I"),
    once(Command::Map, "Show or hide the ground map", Key::M, "M"),
    once(Command::Margins, "Show or hide the margin board", Key::B, "B"),
    once(Command::Alerts, "Show or hide the alerts", Key::A, "A"),
    once(Command::Viewport, "New viewport", Key::V, "V"),
    once(Command::NextViewport, "Next viewport", Key::Tab, "Tab"),
    keyless(Command::CloseViewport, "Close the viewport"),
    keyless(Command::LookAtAll, "Look at every trajectory"),
    keyless(Command::Vectors, "Show or hide vectors"),
    keyless(Command::Access, "Show or hide lines of sight"),
    keyless(Command::Shadows, "Show or hide shadow arcs"),
    once(Command::Palette, "All commands, objects and events", Key::P, "Ctrl+P"),
];

/// The command of a key without Ctrl or Alt. Shift counts only for a key that has a binding with it.
fn of(key: Key, shift: bool, repeat: bool) -> Option<Command> {
    // On the key of plus, without Shift.
    let key = if key == Key::Equals { Key::Plus } else { key };
    let own = BINDINGS.iter().filter(|b| b.key == Some(key) && b.command != Command::Palette);
    let binding = own.min_by_key(|b| b.shift != shift)?;
    (binding.repeats || !repeat).then_some(binding.command)
}

/// The commands of the keys pressed since the last frame; while text is typed only the palette's. They are taken from
/// the input, so that Space does not also press a button.
pub fn pressed(ctx: &Context) -> Vec<Command> {
    let typing = ctx.text_edit_focused();
    let mut commands = vec![];
    if !typing {
        // Tab is the next viewport's, not the next button's.
        ctx.memory_mut(|memory| memory.move_focus(FocusDirection::None));
    }
    ctx.input_mut(|input| {
        if input.consume_key(Modifiers::COMMAND, Key::P) {
            commands.push(Command::Palette);
        }
        input.events.retain(|event| match event {
            Event::Key { key, pressed: true, repeat, modifiers, .. }
                if !typing && !modifiers.command && !modifiers.ctrl && !modifiers.alt =>
            {
                let command = of(*key, modifiers.shift, *repeat);
                commands.extend(command);
                command.is_none()
            }
            _ => true,
        });
    });
    commands
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_two_commands_share_a_key_and_shift_matters_only_where_bound() {
        for (k, a) in BINDINGS.iter().enumerate() {
            assert!(
                a.key.is_none()
                    || BINDINGS[..k].iter().all(|b| (a.key, a.shift) != (b.key, b.shift)),
                "{}",
                a.name
            );
        }
        assert_eq!(of(Key::L, true, false), Some(Command::Faster(2.0)));
        assert_eq!(of(Key::Space, true, false), Some(Command::PlayPause));
        assert_eq!(of(Key::Equals, false, true), Some(Command::Zoom(0.5)));
        assert_eq!((of(Key::Space, false, true), of(Key::P, false, false)), (None, None));
    }
}
