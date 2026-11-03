const canvas = document.querySelector("#screen");
const context = canvas.getContext("2d");
const status = document.querySelector("#status");
const statusText = status.querySelector("strong");
const message = document.querySelector("#message");
const buttons = [...document.querySelectorAll("[data-button]")];
let penColor = "#000000";
let fillColor = "#ffffff";
let penWidth = 1;
let font = 0;

const glyphs = {
  " ": ["00000","00000","00000","00000","00000","00000","00000"],
  "!": ["00100","00100","00100","00100","00100","00000","00100"],
  "\"": ["01010","01010","01010","00000","00000","00000","00000"],
  "#": ["01010","11111","01010","01010","11111","01010","00000"],
  "%": ["11001","11010","00100","01000","10110","00110","00000"],
  "&": ["01100","10010","10100","01000","10101","10010","01101"],
  "'": ["00100","00100","01000","00000","00000","00000","00000"],
  "(": ["00010","00100","01000","01000","01000","00100","00010"],
  ")": ["01000","00100","00010","00010","00010","00100","01000"],
  "*": ["00000","10101","01110","11111","01110","10101","00000"],
  "+": ["00000","00100","00100","11111","00100","00100","00000"],
  ",": ["00000","00000","00000","00000","00110","00100","01000"],
  "-": ["00000","00000","00000","11111","00000","00000","00000"],
  ".": ["00000","00000","00000","00000","00000","00110","00110"],
  "/": ["00001","00010","00100","01000","10000","00000","00000"],
  "0": ["01110","10001","10011","10101","11001","10001","01110"],
  "1": ["00100","01100","00100","00100","00100","00100","01110"],
  "2": ["01110","10001","00001","00010","00100","01000","11111"],
  "3": ["11110","00001","00001","01110","00001","00001","11110"],
  "4": ["00010","00110","01010","10010","11111","00010","00010"],
  "5": ["11111","10000","10000","11110","00001","00001","11110"],
  "6": ["01110","10000","10000","11110","10001","10001","01110"],
  "7": ["11111","00001","00010","00100","01000","01000","01000"],
  "8": ["01110","10001","10001","01110","10001","10001","01110"],
  "9": ["01110","10001","10001","01111","00001","00001","01110"],
  ":": ["00000","00110","00110","00000","00110","00110","00000"],
  ";": ["00000","00110","00110","00000","00110","00100","01000"],
  "<": ["00010","00100","01000","10000","01000","00100","00010"],
  "=": ["00000","00000","11111","00000","11111","00000","00000"],
  ">": ["01000","00100","00010","00001","00010","00100","01000"],
  "?": ["01110","10001","00001","00010","00100","00000","00100"],
  "@": ["01110","10001","10111","10101","10111","10000","01110"],
  "A": ["01110","10001","10001","11111","10001","10001","10001"],
  "B": ["11110","10001","10001","11110","10001","10001","11110"],
  "C": ["01110","10001","10000","10000","10000","10001","01110"],
  "D": ["11110","10001","10001","10001","10001","10001","11110"],
  "E": ["11111","10000","10000","11110","10000","10000","11111"],
  "F": ["11111","10000","10000","11110","10000","10000","10000"],
  "G": ["01110","10001","10000","10111","10001","10001","01110"],
  "H": ["10001","10001","10001","11111","10001","10001","10001"],
  "I": ["01110","00100","00100","00100","00100","00100","01110"],
  "J": ["00001","00001","00001","00001","10001","10001","01110"],
  "K": ["10001","10010","10100","11000","10100","10010","10001"],
  "L": ["10000","10000","10000","10000","10000","10000","11111"],
  "M": ["10001","11011","10101","10101","10001","10001","10001"],
  "N": ["10001","11001","10101","10011","10001","10001","10001"],
  "O": ["01110","10001","10001","10001","10001","10001","01110"],
  "P": ["11110","10001","10001","11110","10000","10000","10000"],
  "Q": ["01110","10001","10001","10001","10101","10010","01101"],
  "R": ["11110","10001","10001","11110","10100","10010","10001"],
  "S": ["01111","10000","10000","01110","00001","00001","11110"],
  "T": ["11111","00100","00100","00100","00100","00100","00100"],
  "U": ["10001","10001","10001","10001","10001","10001","01110"],
  "V": ["10001","10001","10001","10001","10001","01010","00100"],
  "W": ["10001","10001","10001","10101","10101","10101","01010"],
  "X": ["10001","10001","01010","00100","01010","10001","10001"],
  "Y": ["10001","10001","01010","00100","00100","00100","00100"],
  "Z": ["11111","00001","00010","00100","01000","10000","11111"],
  "[": ["01110","01000","01000","01000","01000","01000","01110"],
  "\\": ["10000","01000","00100","00010","00001","00000","00000"],
  "]": ["01110","00010","00010","00010","00010","00010","01110"],
  "_": ["00000","00000","00000","00000","00000","00000","11111"]
};

const fontMetrics = [
  { scale: 2, advance: 10 },
  { scale: 3, advance: 15 },
  { scale: 4, advance: 20 },
  { scale: 6, advance: 30 },
  { scale: 2, advance: 10 },
  { scale: 3, advance: 15 },
  { scale: 4, advance: 20 },
  { scale: 6, advance: 30 },
  { scale: 2, advance: 8 },
  { scale: 1, advance: 6 }
];

function resetScreen(color = "#ffffff") {
  context.fillStyle = color;
  context.fillRect(0, 0, canvas.width, canvas.height);
  context.imageSmoothingEnabled = false;
}

function pixel(x, y, color = penColor, width = penWidth) {
  const size = Math.max(1, Math.round(width));
  const offset = Math.floor((size - 1) / 2);
  context.fillStyle = color;
  context.fillRect(Math.round(x) - offset, Math.round(y) - offset, size, size);
}

function line(x1, y1, x2, y2) {
  let x = Math.round(x1);
  let y = Math.round(y1);
  const targetX = Math.round(x2);
  const targetY = Math.round(y2);
  const dx = Math.abs(targetX - x);
  const sx = x < targetX ? 1 : -1;
  const dy = -Math.abs(targetY - y);
  const sy = y < targetY ? 1 : -1;
  let error = dx + dy;
  while (true) {
    pixel(x, y);
    if (x === targetX && y === targetY) break;
    const doubled = error * 2;
    if (doubled >= dy) {
      error += dy;
      x += sx;
    }
    if (doubled <= dx) {
      error += dx;
      y += sy;
    }
  }
}

function rectangle(x, y, width, height) {
  context.fillStyle = fillColor;
  context.fillRect(x, y, width, height);
  for (let offset = 0; offset < penWidth; offset++) {
    line(x + offset, y + offset, x + width - 1 - offset, y + offset);
    line(x + offset, y + height - 1 - offset, x + width - 1 - offset, y + height - 1 - offset);
    line(x + offset, y + offset, x + offset, y + height - 1 - offset);
    line(x + width - 1 - offset, y + offset, x + width - 1 - offset, y + height - 1 - offset);
  }
}

function circle(centerX, centerY, radius) {
  context.fillStyle = fillColor;
  for (let y = -radius; y <= radius; y++) {
    const halfWidth = Math.floor(Math.sqrt(radius * radius - y * y));
    context.fillRect(centerX - halfWidth, centerY + y, halfWidth * 2 + 1, 1);
  }
  let x = radius;
  let y = 0;
  let error = 1 - radius;
  while (x >= y) {
    [[x,y],[y,x],[-y,x],[-x,y],[-x,-y],[-y,-x],[y,-x],[x,-y]]
      .forEach(([dx, dy]) => pixel(centerX + dx, centerY + dy));
    y++;
    if (error < 0) {
      error += 2 * y + 1;
    } else {
      x--;
      error += 2 * (y - x) + 1;
    }
  }
}

function pixelText(text, x, baseline, selectedFont, opaque) {
  const metrics = fontMetrics[selectedFont] || fontMetrics[0];
  const top = Math.round(baseline - metrics.scale * 7);
  if (opaque) {
    context.fillStyle = fillColor;
    context.fillRect(x, top, text.length * metrics.advance, metrics.scale * 7);
  }
  [...text].forEach((character, index) => {
    const glyph = glyphs[character] || glyphs[character.toUpperCase()] || glyphs["?"];
    glyph.forEach((row, rowIndex) => {
      [...row].forEach((value, columnIndex) => {
        if (value === "1") {
          context.fillStyle = penColor;
          context.fillRect(
            Math.round(x + index * metrics.advance + columnIndex * metrics.scale),
            top + rowIndex * metrics.scale,
            metrics.scale,
            metrics.scale
          );
        }
      });
    });
  });
}

function execute(command) {
  switch (command.op) {
    case "reset":
      penColor = "#000000";
      fillColor = "#ffffff";
      penWidth = 1;
      font = 0;
      resetScreen();
      break;
    case "setPenColor":
      penColor = command.color;
      break;
    case "setFillColor":
      fillColor = command.color;
      break;
    case "setPenWidth":
      penWidth = command.width;
      break;
    case "setFont":
      font = command.font;
      break;
    case "clearScreen":
      resetScreen(command.color);
      break;
    case "drawLine":
      line(command.x1, command.y1, command.x2, command.y2);
      break;
    case "drawPixel":
      pixel(command.x, command.y);
      break;
    case "drawRectangle":
      rectangle(command.x, command.y, command.width, command.height);
      break;
    case "drawCircle":
      circle(command.x, command.y, command.radius);
      break;
    case "printAt":
      pixelText(command.text, command.x, command.y, command.font ?? font, command.opaque);
      break;
    case "clearLine": {
      context.fillStyle = command.color;
      context.fillRect(command.x, command.y, 160 - command.x, command.height);
      break;
    }
    case "status":
      status.className = `status ${command.state}`;
      statusText.textContent = command.state;
      message.textContent = command.message;
      break;
  }
}

function sendButton(button, state) {
  fetch("/button", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ button, state })
  });
}

for (const button of buttons) {
  const name = button.dataset.button;
  const press = event => {
    event.preventDefault();
    if (button.classList.contains("active")) return;
    button.classList.add("active");
    sendButton(name, "down");
  };
  const release = event => {
    event.preventDefault();
    if (!button.classList.contains("active")) return;
    button.classList.remove("active");
    sendButton(name, "up");
  };
  button.addEventListener("pointerdown", press);
  button.addEventListener("pointerup", release);
  button.addEventListener("pointercancel", release);
  button.addEventListener("pointerleave", release);
}

const keyButtons = {
  ArrowLeft: "left",
  Enter: "check",
  ArrowRight: "right"
};

window.addEventListener("keydown", event => {
  const name = keyButtons[event.key];
  if (!name || event.repeat) return;
  event.preventDefault();
  document.querySelector(`[data-button="${name}"]`).classList.add("active");
  sendButton(name, "down");
});

window.addEventListener("keyup", event => {
  const name = keyButtons[event.key];
  if (!name) return;
  event.preventDefault();
  document.querySelector(`[data-button="${name}"]`).classList.remove("active");
  sendButton(name, "up");
});

document.querySelector("#restart").addEventListener("click", () => {
  fetch("/restart", { method: "POST" });
});

const events = new EventSource("/events");
events.onmessage = event => {
  try {
    execute(JSON.parse(event.data));
  } catch {
    message.textContent = event.data;
  }
};
events.onerror = () => {
  status.className = "status error";
  statusText.textContent = "disconnected";
  message.textContent = "The simulator server is not reachable.";
};

resetScreen();
