const { spawn, spawnSync } = require("child_process");
const fs = require("fs");
const http = require("http");
const path = require("path");

const root = path.resolve(__dirname, "..");
const webRoot = path.join(__dirname, "web");
const executable = path.join(__dirname, "build", "brain-program");
const port = Number(process.env.PORT || 4173);
const clients = new Set();
let program;
let restartTimer;
let history = [];
let currentStatus = { op: "status", state: "starting", message: "Starting simulator..." };

function sendEvent(message) {
  const payload = `data: ${message}\n\n`;
  for (const client of clients) {
    client.write(payload);
  }
}

function sendStatus(state, message) {
  currentStatus = { op: "status", state, message };
  sendEvent(JSON.stringify(currentStatus));
}

function compile() {
  sendStatus("building", "Building src/main.cpp...");
  const result = spawnSync("/usr/bin/clang++", [
    "-std=c++17",
    "-pthread",
    `-I${path.join(__dirname, "include")}`,
    path.join(root, "src", "main.cpp"),
    "-o",
    executable
  ], { encoding: "utf8" });

  if (result.status !== 0) {
    sendStatus("error", result.stderr || result.stdout || "Build failed");
    return false;
  }
  return true;
}

function stopProgram() {
  if (program) {
    program.kill();
    program = undefined;
  }
}

function startProgram() {
  stopProgram();
  history = [];
  sendEvent(JSON.stringify({ op: "reset" }));
  if (!compile()) {
    return;
  }

  const child = spawn(executable, [], { stdio: ["pipe", "pipe", "pipe"] });
  program = child;
  let stdout = "";
  child.stdout.on("data", data => {
    stdout += data.toString();
    const lines = stdout.split("\n");
    stdout = lines.pop();
    for (const line of lines) {
      if (!line.trim()) continue;
      history.push(line);
      sendEvent(line);
    }
  });
  child.stderr.on("data", data => sendStatus("error", data.toString()));
  child.on("exit", code => {
    if (program === child) {
      sendStatus(code === 0 ? "stopped" : "error", `Program exited with code ${code}`);
      program = undefined;
    }
  });
  sendStatus("running", "src/main.cpp is running");
}

function serveFile(request, response) {
  const requestPath = request.url === "/" ? "/index.html" : request.url;
  const filePath = path.resolve(webRoot, `.${requestPath}`);
  if (!filePath.startsWith(webRoot) || !fs.existsSync(filePath)) {
    response.writeHead(404);
    response.end("Not found");
    return;
  }
  const extension = path.extname(filePath);
  const contentType = extension === ".js" ? "text/javascript" :
    extension === ".css" ? "text/css" : "text/html";
  response.writeHead(200, { "Content-Type": `${contentType}; charset=utf-8` });
  fs.createReadStream(filePath).pipe(response);
}

const server = http.createServer((request, response) => {
  if (request.method === "GET" && request.url === "/events") {
    response.writeHead(200, {
      "Content-Type": "text/event-stream",
      "Cache-Control": "no-cache",
      "Connection": "keep-alive"
    });
    clients.add(response);
    response.write(`data: ${JSON.stringify({ op: "reset" })}\n\n`);
    for (const message of history) {
      response.write(`data: ${message}\n\n`);
    }
    response.write(`data: ${JSON.stringify(currentStatus)}\n\n`);
    request.on("close", () => clients.delete(response));
    return;
  }

  if (request.method === "POST" && request.url === "/button") {
    let body = "";
    request.on("data", data => body += data);
    request.on("end", () => {
      try {
        const event = JSON.parse(body);
        if (program && ["left", "check", "right"].includes(event.button) &&
            ["down", "up"].includes(event.state)) {
          program.stdin.write(`button ${event.button} ${event.state}\n`);
        }
        response.writeHead(204);
        response.end();
      } catch {
        response.writeHead(400);
        response.end("Invalid button event");
      }
    });
    return;
  }

  if (request.method === "POST" && request.url === "/restart") {
    startProgram();
    response.writeHead(204);
    response.end();
    return;
  }

  serveFile(request, response);
});

[
  path.join(root, "src", "main.cpp"),
  path.join(__dirname, "include", "vex.h")
].forEach(file => {
  fs.watch(file, () => {
    clearTimeout(restartTimer);
    restartTimer = setTimeout(startProgram, 250);
  });
});

server.listen(port, "127.0.0.1", () => {
  console.log(`Simulator running at http://127.0.0.1:${port}`);
  startProgram();
});

process.on("SIGINT", () => {
  stopProgram();
  server.close(() => process.exit(0));
});
