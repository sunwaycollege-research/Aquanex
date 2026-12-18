const express = require('express');
const http = require('http');
const fs = require('fs');
const path = require('path');
const { spawn, spawnSync } = require('child_process');
const { SerialPort } = require('serialport');
const { ReadlineParser } = require('@serialport/parser-readline');
require('dotenv').config();

const app = express();
const server = http.createServer(app);
app.use(express.json());
app.use(express.static(path.join(__dirname, 'public')));

const HOST = process.env.HOST || '127.0.0.1';
const PORT = Number(process.env.PORT || 3000);
const BAUD_RATE = Number(process.env.BAUD_RATE || 9600);
const SERIAL_PORT = process.env.SERIAL_PORT || 'auto';
const OBSTACLE_CM = Number(process.env.OBSTACLE_CM || 10);
const FAIL_CLOSED_NO_ECHO = String(process.env.FAIL_CLOSED_NO_ECHO || '').toLowerCase() === 'true';

const SENSOR_STALE_MS = 1200;
const VISION_TIMEOUT_MS = 1500;
const MANUAL_TIMEOUT_MS = 900;
const SERIAL_KEEPALIVE_MS = 400;
const FISH_PREVIEW_STALE_MS = 1000;

const DEFAULT_STATUS = { front: null, right: null, back: null, left: null, movement: 'STOP', obstacle: false };
const FISH_SCRIPT = path.join(__dirname, 'fish_controller.py');
const VENV_DIR = path.join(__dirname, '.venv');
const VENV_PYTHON = process.platform === 'win32'
  ? path.join(VENV_DIR, 'Scripts', 'python.exe')
  : path.join(VENV_DIR, 'bin', 'python');

let port = null;
let parser = null;
let connectPromise = null;
let mode = 'manual'; // manual | fish
let connected = false;
let lastTelemetryAt = 0;
let lastVisionAt = 0;
let lastManualAt = 0;
let lastSerialWriteAt = 0;
let lastCommand = 'X';
let status = { ...DEFAULT_STATUS };
let latestFishFrame = null;
let lastFishFrameAt = 0;

let fishProc = null;
let fishStopPromise = null;
let fishGeneration = 0;
let fishCameraIndex = Number.isFinite(Number(process.env.CAMERA_INDEX)) ? Number(process.env.CAMERA_INDEX) : 1;
let fishProcess = {
  state: 'stopped', // stopped | installing | starting | running | stopping | error
  pid: null,
  error: null,
  lastLog: '',
  cameraIndex: fishCameraIndex
};

const COMMANDS = new Set(['W', 'S', 'A', 'D', 'Q', 'E', 'Z', 'C', 'X']);
const BLOCKS = {
  W: ['front'], S: ['back'], A: ['left'], D: ['right'],
  Q: ['front', 'left'], E: ['front', 'right'],
  Z: ['back', 'left'], C: ['back', 'right'], X: []
};

function freshSensors() {
  return lastTelemetryAt > 0 && (Date.now() - lastTelemetryAt < SENSOR_STALE_MS);
}

// -2.0 (fault/uninitialized), null/NaN, and 0 <= cm < OBSTACLE_CM fail closed.
// -1.0 (clean out-of-range timeout) is clear unless FAIL_CLOSED_NO_ECHO=true.
function sensorBlockedValue(cm) {
  if (cm == null) return true;
  const n = Number(cm);
  if (!Number.isFinite(n)) return true;
  if (n <= -1.5) return true;
  if (FAIL_CLOSED_NO_ECHO && n < 0) return true;
  return n >= 0 && n < OBSTACLE_CM;
}

function blocked(cmd) {
  if (cmd === 'X') return false;
  if (!freshSensors()) return true;
  return (BLOCKS[cmd] || []).some(side => sensorBlockedValue(status[side]));
}

function writeCommand(cmd) {
  if (!COMMANDS.has(cmd)) return false;
  if (!port || !port.isOpen) return false;
  port.write(cmd + '\n');
  lastCommand = cmd;
  lastSerialWriteAt = Date.now();
  return true;
}

function stop() {
  const ok = writeCommand('X');
  lastCommand = 'X';
  lastManualAt = 0;
  return ok;
}

function resetSerialState() {
  connected = false;
  lastCommand = 'X';
  lastTelemetryAt = 0;
  lastManualAt = 0;
  status = { ...DEFAULT_STATUS };
  port = null;
  parser = null;
}

async function drainPort(activePort, timeoutMs = 300) {
  if (!activePort || !activePort.isOpen) return;
  await Promise.race([
    new Promise(resolve => activePort.drain(() => resolve())),
    new Promise(resolve => setTimeout(resolve, timeoutMs))
  ]);
}

async function disconnectSerial() {
  const activePort = port;
  stop();
  if (activePort && activePort.isOpen) {
    await drainPort(activePort);
    await new Promise(resolve => activePort.close(() => resolve()));
  }
  resetSerialState();
}

async function connectSerial(requested = SERIAL_PORT) {
  if (port?.isOpen) return { connected: true, path: port.path };
  if (connectPromise) return connectPromise;

  connectPromise = (async () => {
    const ports = await SerialPort.list();
    let selected = requested;
    if (!selected || selected.toLowerCase() === 'auto') {
      const candidate = ports.find(p =>
        /arduino|ch340|usb.?serial|usb serial/i.test(`${p.manufacturer || ''} ${p.friendlyName || ''} ${p.pnpId || ''}`)
      ) || ports[0];
      if (!candidate) throw new Error('No serial ports found. Connect the Arduino Mega by USB.');
      selected = candidate.path;
    }

    const nextPort = new SerialPort({ path: selected, baudRate: BAUD_RATE, autoOpen: false });
    const nextParser = nextPort.pipe(new ReadlineParser({ delimiter: '\n' }));

    nextParser.on('data', line => {
      try {
        const data = JSON.parse(line.trim());
        if (['front', 'right', 'back', 'left'].every(k => Object.prototype.hasOwnProperty.call(data, k))) {
          status = { ...status, ...data };
          lastTelemetryAt = Date.now();
        }
      } catch (_) { /* ignore non-JSON serial messages such as OMNI_ROBOT_READY */ }
    });

    nextPort.on('open', () => {
      connected = true;
      lastTelemetryAt = 0;
      lastCommand = 'X';
    });
    nextPort.on('close', () => {
      if (port === nextPort) resetSerialState();
    });
    nextPort.on('error', err => {
      console.error('Serial error:', err.message);
      if (!nextPort.isOpen && port === nextPort) resetSerialState();
    });

    await new Promise((resolve, reject) => nextPort.open(err => (err ? reject(err) : resolve())));
    port = nextPort;
    parser = nextParser;
    connected = true;
    return { connected: true, path: selected };
  })();

  try {
    return await connectPromise;
  } finally {
    connectPromise = null;
  }
}

function hasFishPackages(cmd, baseArgs) {
  const res = spawnSync(cmd, [...baseArgs, '-c', 'import cv2, numpy, requests'], { stdio: 'ignore' });
  return res.status === 0;
}

function findBasePython() {
  const candidates = process.platform === 'win32'
    ? [{ cmd: 'py', baseArgs: ['-3'] }, { cmd: 'python', baseArgs: [] }]
    : [{ cmd: 'python3', baseArgs: [] }, { cmd: 'python', baseArgs: [] }];
  for (const c of candidates) {
    const res = spawnSync(c.cmd, [...c.baseArgs, '--version'], { stdio: 'ignore' });
    if (res.status === 0) return c;
  }
  return null;
}

function runCommandAsync(cmd, args, cwd) {
  return new Promise((resolve, reject) => {
    const child = spawn(cmd, args, { cwd, stdio: ['ignore', 'pipe', 'pipe'] });
    let errText = '';
    child.stdout.on('data', d => {
      const line = d.toString().trim().split(/\r?\n/).pop();
      if (line) fishProcess.lastLog = line;
    });
    child.stderr.on('data', d => {
      const line = d.toString().trim().split(/\r?\n/).pop();
      if (line) errText = line;
    });
    child.on('error', reject);
    child.on('close', code => {
      if (code === 0) resolve();
      else reject(new Error(errText || `${cmd} exited with code ${code}`));
    });
  });
}

async function ensureFishPython(gen) {
  if (fs.existsSync(VENV_PYTHON) && hasFishPackages(VENV_PYTHON, [])) {
    return { cmd: VENV_PYTHON, baseArgs: [] };
  }

  const base = findBasePython();
  if (!base) {
    throw new Error('Python 3.10+ was not found. Install Python and add it to PATH.');
  }
  if (hasFishPackages(base.cmd, base.baseArgs)) {
    return base;
  }

  fishProcess = { ...fishProcess, state: 'installing', error: null, lastLog: 'Setting up Python virtual environment...' };
  if (!fs.existsSync(VENV_PYTHON)) {
    await runCommandAsync(base.cmd, [...base.baseArgs, '-m', 'venv', VENV_DIR], __dirname);
  }
  if (mode !== 'fish' || gen !== fishGeneration) return null;

  fishProcess.lastLog = 'Installing Python packages (OpenCV, NumPy, Requests)...';
  await runCommandAsync(VENV_PYTHON, ['-m', 'pip', 'install', '-r', path.join(__dirname, 'requirements.txt')], __dirname);
  if (mode !== 'fish' || gen !== fishGeneration) return null;
  return { cmd: VENV_PYTHON, baseArgs: [] };
}

async function stopFishTracker() {
  latestFishFrame = null;
  lastFishFrameAt = 0;
  if (fishStopPromise) return fishStopPromise;
  const proc = fishProc;
  if (!proc) {
    if (fishProcess.state !== 'error') {
      fishProcess = { ...fishProcess, state: 'stopped', pid: null };
    }
    return;
  }

  fishProcess = { ...fishProcess, state: 'stopping', error: null };
  fishStopPromise = new Promise(resolve => {
    let settled = false;
    const done = () => {
      if (settled) return;
      settled = true;
      clearTimeout(killTimer);
      resolve();
    };
    proc.once('close', done);
    const killTimer = setTimeout(() => {
      try { proc.kill(); } catch (_) {}
      done();
    }, 1800);

    try {
      if (proc.stdin && !proc.stdin.destroyed) {
        proc.stdin.write('QUIT\n');
        proc.stdin.end();
      } else {
        proc.kill();
      }
    } catch (_) {
      try { proc.kill(); } catch (_) {}
    }
  }).finally(() => {
    fishStopPromise = null;
  });

  return fishStopPromise;
}

async function startFishTracker() {
  const gen = ++fishGeneration;
  await stopFishTracker();
  if (mode !== 'fish' || gen !== fishGeneration) return;

  fishProcess = {
    state: 'starting',
    pid: null,
    error: null,
    lastLog: 'Starting fish tracker...',
    cameraIndex: fishCameraIndex
  };

  let runner;
  try {
    runner = await ensureFishPython(gen);
  } catch (err) {
    if (gen === fishGeneration) {
      fishProcess = { state: 'error', pid: null, error: err.message, lastLog: err.message, cameraIndex: fishCameraIndex };
      console.error('[fish-tracker]', err.message);
    }
    return;
  }

  if (!runner || mode !== 'fish' || gen !== fishGeneration) return;

  const targetHost = HOST === '0.0.0.0' ? '127.0.0.1' : HOST;
  const child = spawn(runner.cmd, [...runner.baseArgs, FISH_SCRIPT, '--managed'], {
    cwd: __dirname,
    stdio: ['pipe', 'pipe', 'pipe'],
    env: {
      ...process.env,
      CAMERA_INDEX: String(fishCameraIndex),
      SERVER_URL: `http://${targetHost}:${PORT}/api/auto-command`,
      FRAME_URL: `http://${targetHost}:${PORT}/api/fish/frame`,
      PYTHONUNBUFFERED: '1'
    }
  });

  fishProc = child;
  fishProcess = {
    state: 'starting',
    pid: child.pid || null,
    error: null,
    lastLog: 'Opening camera...',
    cameraIndex: fishCameraIndex
  };

  let lastStderr = '';
  const handleLines = (chunk, isErr) => {
    const lines = chunk.toString().split(/\r?\n/).map(s => s.trim()).filter(Boolean);
    for (const line of lines) {
      console.log(`[fish-tracker] ${line}`);
      if (fishProc === child) {
        fishProcess.lastLog = line;
        if (isErr) lastStderr = line;
        if (!isErr && line.includes('Fish tracker started')) {
          fishProcess.state = 'running';
        }
      }
    }
  };

  child.stdout.on('data', d => handleLines(d, false));
  child.stderr.on('data', d => handleLines(d, true));

  child.on('error', err => {
    if (fishProc !== child) return;
    fishProc = null;
    stop();
    fishProcess = {
      state: 'error',
      pid: null,
      error: err.message,
      lastLog: err.message,
      cameraIndex: fishCameraIndex
    };
  });

  child.on('close', code => {
    if (fishProc !== child) return;
    fishProc = null;
    if (mode === 'fish') stop();
    const expectedStop = mode !== 'fish' || fishProcess.state === 'stopping';
    if (expectedStop || code === 0) {
      fishProcess = {
        state: 'stopped',
        pid: null,
        error: null,
        lastLog: code === 0 ? 'Fish tracker stopped.' : fishProcess.lastLog,
        cameraIndex: fishCameraIndex
      };
    } else {
      fishProcess = {
        state: 'error',
        pid: null,
        error: lastStderr || `Fish tracker exited with code ${code}`,
        lastLog: lastStderr || `Fish tracker exited with code ${code}`,
        cameraIndex: fishCameraIndex
      };
    }
  });
}

app.get('/api/ports', async (_req, res) => {
  try { res.json(await SerialPort.list()); }
  catch (e) { res.status(500).json({ error: e.message }); }
});

app.post('/api/connect', async (req, res) => {
  try { res.json(await connectSerial(req.body?.port || 'auto')); }
  catch (e) { res.status(400).json({ error: e.message }); }
});

app.post('/api/disconnect', async (_req, res) => {
  try {
    await disconnectSerial();
    res.json({ ok: true });
  } catch (e) {
    res.status(500).json({ error: e.message });
  }
});

app.post('/api/mode', async (req, res) => {
  const next = req.body?.mode;
  if (!['manual', 'fish'].includes(next)) return res.status(400).json({ error: 'Invalid mode' });
  if (req.body?.cameraIndex !== undefined) {
    const idx = Number(req.body.cameraIndex);
    if (!Number.isInteger(idx) || idx < 0 || idx > 9) {
      return res.status(400).json({ error: 'Invalid camera index' });
    }
    fishCameraIndex = idx;
    fishProcess.cameraIndex = idx;
  }

  stop();
  mode = next;
  lastVisionAt = 0;

  if (next === 'fish') {
    startFishTracker();
  } else {
    fishGeneration++;
    await stopFishTracker();
    fishProcess = { ...fishProcess, state: 'stopped', pid: null, error: null };
  }
  res.json({ mode, fishProcess });
});

app.post('/api/fish/restart', async (req, res) => {
  if (req.body?.cameraIndex !== undefined) {
    const idx = Number(req.body.cameraIndex);
    if (!Number.isInteger(idx) || idx < 0 || idx > 9) {
      return res.status(400).json({ error: 'Invalid camera index' });
    }
    fishCameraIndex = idx;
    fishProcess.cameraIndex = idx;
  }
  stop();
  mode = 'fish';
  lastVisionAt = 0;
  startFishTracker();
  res.json({ ok: true, mode, fishProcess });
});

app.post('/api/fish/stop', async (_req, res) => {
  stop();
  fishGeneration++;
  await stopFishTracker();
  res.json({ ok: true, fishProcess });
});

app.post('/api/fish/frame', express.raw({ type: 'image/jpeg', limit: '512kb' }), (req, res) => {
  if (mode !== 'fish') return res.status(409).json({ error: 'Fish Automatic mode is not selected.' });
  if (!Buffer.isBuffer(req.body) || req.body.length === 0) {
    return res.status(400).json({ error: 'Expected a JPEG camera frame.' });
  }
  latestFishFrame = req.body;
  lastFishFrameAt = Date.now();
  res.sendStatus(204);
});

app.get('/api/fish/frame', (_req, res) => {
  if (!latestFishFrame || Date.now() - lastFishFrameAt >= FISH_PREVIEW_STALE_MS) {
    return res.sendStatus(404);
  }
  res.set('Cache-Control', 'no-store');
  res.type('image/jpeg').send(latestFishFrame);
});

app.post('/api/stop', (_req, res) => {
  stop();
  res.json({ ok: true, command: 'X', connected });
});

app.post('/api/control', (req, res) => {
  const cmd = String(req.body?.command || '').toUpperCase();
  if (!COMMANDS.has(cmd)) return res.status(400).json({ error: 'Invalid movement command' });

  // STOP ('X') is always allowed regardless of active mode.
  if (cmd === 'X') {
    if (!writeCommand('X')) {
      lastCommand = 'X';
      return res.status(503).json({ error: 'Arduino is not connected.' });
    }
    lastManualAt = 0;
    return res.json({ ok: true, command: 'X' });
  }

  if (mode !== 'manual') {
    return res.status(409).json({ error: 'Manual controls are disabled in Fish Automatic mode.' });
  }
  if (blocked(cmd)) {
    stop();
    return res.status(423).json({ error: 'Movement blocked by obstacle or stale/faulty sensor data.' });
  }
  if (!writeCommand(cmd)) return res.status(503).json({ error: 'Arduino is not connected.' });
  lastManualAt = Date.now();
  res.json({ ok: true, command: cmd });
});

app.post('/api/auto-command', (req, res) => {
  if (mode !== 'fish') return res.status(409).json({ error: 'Fish Automatic mode is not selected.' });
  const cmd = String(req.body?.command || '').toUpperCase();
  if (!COMMANDS.has(cmd)) return res.status(400).json({ error: 'Invalid fish movement command' });
  lastVisionAt = Date.now();
  if (fishProc && fishProcess.state === 'starting') {
    fishProcess.state = 'running';
  }
  if (cmd !== 'X' && blocked(cmd)) {
    stop();
    return res.status(423).json({ ok: false, blocked: true, command: 'X' });
  }
  if (!writeCommand(cmd)) return res.status(503).json({ error: 'Arduino is not connected.' });
  res.json({ ok: true, command: cmd });
});

app.get('/api/status', (_req, res) => {
  const visionFresh = lastVisionAt > 0 && (Date.now() - lastVisionAt < VISION_TIMEOUT_MS);
  if (mode === 'fish' && !visionFresh && lastCommand !== 'X') stop();
  res.json({
    connected,
    mode,
    status,
    sensorsFresh: freshSensors(),
    visionFresh,
    lastCommand,
    serialPath: port?.path || null,
    fishPreviewFresh: mode === 'fish' && latestFishFrame !== null
      && Date.now() - lastFishFrameAt < FISH_PREVIEW_STALE_MS,
    obstacleCm: OBSTACLE_CM,
    failClosedNoEcho: FAIL_CLOSED_NO_ECHO,
    fishProcess
  });
});

const watchdog = setInterval(() => {
  const now = Date.now();
  if (mode === 'fish' && lastCommand !== 'X' && now - lastVisionAt > VISION_TIMEOUT_MS) {
    stop();
    return;
  }
  if (mode === 'manual' && lastCommand !== 'X' && now - lastManualAt > MANUAL_TIMEOUT_MS) {
    stop();
    return;
  }
  if (lastCommand !== 'X') {
    if (blocked(lastCommand)) {
      stop();
      return;
    }
    if (port?.isOpen && now - lastSerialWriteAt >= SERIAL_KEEPALIVE_MS) {
      writeCommand(lastCommand);
    }
  }
}, 150);

let shuttingDown = false;
async function shutdown() {
  if (shuttingDown) return;
  shuttingDown = true;
  clearInterval(watchdog);
  fishGeneration++;
  stop();
  try { await stopFishTracker(); } catch (_) {}
  try { await disconnectSerial(); } catch (_) {}
  server.close(() => process.exit(0));
  setTimeout(() => process.exit(0), 1000).unref();
}

['SIGINT', 'SIGTERM', 'SIGBREAK'].forEach(sig => process.on(sig, shutdown));

server.on('error', err => {
  clearInterval(watchdog);
  if (err.code === 'EADDRINUSE') {
    console.error(`Port ${PORT} on ${HOST} is already in use.`);
    console.error(`Another server.js instance may already be running at http://localhost:${PORT}.`);
    console.error('Close the existing robot server window/process before starting a new one (only one instance should own the Arduino COM port).');
    process.exit(1);
  }
  console.error('Server error:', err.message);
  process.exit(1);
});

server.listen(PORT, HOST, () => {
  console.log(`Robot dashboard: http://${HOST === '0.0.0.0' ? 'localhost' : HOST}:${PORT}`);
  if (HOST === '127.0.0.1') console.log(`Open in browser: http://localhost:${PORT}`);
});
