const STORAGE_KEY = "roboat.control-bindings.v1";

const KEYBOARD = {
  forward: ["Forward", ["KeyW", "ArrowUp"]],
  reverse: ["Reverse", ["KeyS", "ArrowDown"]],
  left: ["Turn left", ["KeyA", "ArrowLeft"]],
  right: ["Turn right", ["KeyD", "ArrowRight"]],
  stop: ["Stop", []],
  thrustUp: ["Thrust up", ["Equal", "NumpadAdd"]],
  thrustDown: ["Thrust down", ["Minus", "NumpadSubtract"]],
  actuator: ["Toggle actuator", ["KeyT"]],
};

const XBOX = {
  enable: ["Hold to drive", 5],
  stop: ["Stop", 1],
  thrustUp: ["Thrust up", 12],
  thrustDown: ["Thrust down", 13],
  actuator: ["Toggle actuator", 2],
};
const DEFAULT_BUTTONS = Object.fromEntries(Object.entries(XBOX).map(([action, [, button]]) => [action, button]));

export const xboxButtons = [
  "A", "B", "X", "Y", "LB", "RB", "LT", "RT", "View", "Menu",
  "Left stick click", "Right stick click", "D-pad up", "D-pad down", "D-pad left", "D-pad right",
];

const KEY_NAMES = {
  ArrowUp: "↑", ArrowDown: "↓", ArrowLeft: "←", ArrowRight: "→",
  Equal: "+ / =", Minus: "−", NumpadAdd: "Num +", NumpadSubtract: "Num −",
  BracketLeft: "[", BracketRight: "]", Backslash: "\\", Semicolon: ";",
  Quote: "'", Comma: ",", Period: ".", Slash: "/", Backquote: "`",
};

const KEY_CODE = /^(Key[A-Z]|Digit\d|Arrow(Up|Down|Left|Right)|Numpad(\d|Add|Subtract)|Equal|Minus|BracketLeft|BracketRight|Backslash|Semicolon|Quote|Comma|Period|Slash|Backquote)$/;

function keyCodes(overrides, action) {
  return overrides[action] ? [overrides[action]] : KEYBOARD[action][1];
}

function hasDuplicates(values) {
  return new Set(values).size !== values.length;
}

function loadBindings() {
  let saved;
  try {
    saved = JSON.parse(localStorage.getItem(STORAGE_KEY));
  } catch {
    saved = null;
  }

  const keyboard = {};
  for (const action of Object.keys(KEYBOARD)) {
    const code = saved?.keyboard?.[action];
    if (typeof code === "string" && KEY_CODE.test(code)) keyboard[action] = code;
  }
  if (!keyboard.actuator) {
    const used = new Set(Object.keys(KEYBOARD).filter(action => action !== "actuator")
      .flatMap(action => keyCodes(keyboard, action)));
    if (used.has("KeyT")) {
      keyboard.actuator = "TGVRQBCFJHKLMNOPUXYZ".split("").map(key => "Key" + key)
        .find(code => !used.has(code));
    }
  }
  const codes = Object.keys(KEYBOARD).flatMap(action => keyCodes(keyboard, action));

  const buttons = { ...DEFAULT_BUTTONS };
  for (const action of Object.keys(XBOX)) {
    const button = saved?.xbox?.buttons?.[action];
    if (Number.isInteger(button) && button >= 0 && button < xboxButtons.length) buttons[action] = button;
  }
  if (!Number.isInteger(saved?.xbox?.buttons?.actuator)) {
    const used = Object.keys(XBOX).filter(action => action !== "actuator").map(action => buttons[action]);
    if (used.includes(buttons.actuator)) {
      buttons.actuator = [2, 3, 4, 0, 6].find(button => !used.includes(button));
    }
  }
  return {
    keyboard: hasDuplicates(codes) ? {} : keyboard,
    xbox: {
      stick: saved?.xbox?.stick === 2 ? 2 : 0,
      buttons: hasDuplicates(Object.values(buttons)) ? { ...DEFAULT_BUTTONS } : buttons,
    },
  };
}

function makeRow(container, tag, id, labelText) {
  const row = document.createElement("div");
  const label = document.createElement("label");
  const field = document.createElement(tag);
  label.htmlFor = field.id = id;
  label.textContent = labelText;
  row.className = "binding-row";
  row.append(label, field);
  container.append(row);
  return field;
}

export function setupBindings() {
  let profile = loadBindings();
  let capture = null;
  const fields = document.querySelector("#binding-fields");
  const lockMessage = document.querySelector("#binding-lock");
  const message = document.querySelector("#binding-message");
  const keyboardRows = document.querySelector("#keyboard-bindings");
  const xboxRows = document.querySelector("#xbox-bindings");
  const keyFields = {};
  const xboxFields = {};

  function render() {
    for (const [action, field] of Object.entries(keyFields)) {
      const keys = keyCodes(profile.keyboard, action).map(code => (
        KEY_NAMES[code] ?? code.replace(/^Key|^Digit/, "").replace(/^Numpad/, "Num ")
      ));
      if (action === "stop") keys.push("Esc", "Space");
      field.textContent = capture === action ? "Press a key…" : keys.join(" / ");
    }
    for (const [action, field] of Object.entries(xboxFields)) field.value = profile.xbox.buttons[action];
    stick.value = profile.xbox.stick;
  }

  function save(text) {
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(profile));
      message.textContent = text;
    } catch {
      message.textContent = `${text} Settings are available for this page only.`;
    }
    render();
  }

  for (const [action, [label]] of Object.entries(KEYBOARD)) {
    const field = makeRow(keyboardRows, "button", `key-${action}`, label);
    field.type = "button";
    field.addEventListener("click", () => {
      if (fields.disabled) return;
      field.focus();
      capture = action;
      message.textContent = `Press a key for ${label.toLowerCase()}. Press Esc to cancel.`;
      render();
    });
    field.addEventListener("blur", () => {
      if (capture === action) {
        capture = null;
        render();
        message.textContent = "";
      }
    });
    keyFields[action] = field;
  }

  const stick = makeRow(xboxRows, "select", "xbox-stick", "Drive stick");
  stick.add(new Option("Left stick", "0"));
  stick.add(new Option("Right stick", "2"));
  stick.addEventListener("change", () => {
    if (fields.disabled) return render();
    profile.xbox.stick = Number(stick.value);
    save("Drive stick saved.");
  });
  for (const [action, [label]] of Object.entries(XBOX)) {
    const field = makeRow(xboxRows, "select", `xbox-${action}`, label);
    xboxButtons.forEach((button, index) => field.add(new Option(button, index)));
    field.addEventListener("change", () => {
      if (fields.disabled) return render();
      const button = Number(field.value);
      const conflict = Object.keys(XBOX).find(other => other !== action && profile.xbox.buttons[other] === button);
      if (conflict) {
        message.textContent = `${xboxButtons[button]} is assigned to ${XBOX[conflict][0].toLowerCase()}. Choose a different button.`;
        render();
        return;
      }
      profile.xbox.buttons[action] = button;
      save(`${label} binding saved.`);
    });
    xboxFields[action] = field;
  }

  document.querySelector("#reset-bindings").addEventListener("click", () => {
    if (fields.disabled) return;
    profile = {
      keyboard: {},
      xbox: { stick: 0, buttons: { ...DEFAULT_BUTTONS } },
    };
    save("Default bindings restored.");
  });
  render();

  return {
    get xbox() {
      return profile.xbox;
    },
    lock(disabled) {
      fields.disabled = disabled;
      lockMessage.hidden = !disabled;
      if (disabled && capture) {
        capture = null;
        render();
      }
    },
    captureKey(event) {
      if (!capture) return false;
      if (event.code === "Tab" || event.ctrlKey || event.altKey || event.metaKey || event.isComposing) return true;
      event.preventDefault();
      if (event.repeat) return true;
      if (event.code === "Escape") {
        capture = null;
        render();
        message.textContent = "Binding unchanged.";
        return true;
      }
      if (!KEY_CODE.test(event.code)) {
        message.textContent = "Choose a letter, number, arrow, or punctuation key. Esc cancels.";
        return true;
      }
      const conflict = Object.keys(KEYBOARD).find(action => (
        action !== capture && keyCodes(profile.keyboard, action).includes(event.code)
      ));
      if (conflict) {
        message.textContent = `That key is assigned to ${KEYBOARD[conflict][0].toLowerCase()}. Choose a different key.`;
        return true;
      }
      const label = KEYBOARD[capture][0];
      profile.keyboard[capture] = event.code;
      capture = null;
      save(`${label} binding saved.`);
      return true;
    },
    keyAction(event) {
      const action = Object.keys(KEYBOARD).find(name => keyCodes(profile.keyboard, name).includes(event.code));
      if (action) return action;
      if (!profile.keyboard.thrustUp && ["+", "="].includes(event.key)) return "thrustUp";
      if (!profile.keyboard.thrustDown && event.key === "-") return "thrustDown";
      return null;
    },
  };
}
