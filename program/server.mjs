import { spawn } from 'node:child_process';
import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const windows = process.platform === 'win32';
const environmentPython = new URL(windows ? './.venv/Scripts/python.exe' : './.venv/bin/python', import.meta.url);
const python = process.env.PYTHON || (existsSync(environmentPython)
  ? fileURLToPath(environmentPython)
  : windows ? 'python' : 'python3');

const server = spawn(python, [fileURLToPath(new URL('./server.py', import.meta.url))], { stdio: 'inherit' });
server.on('error', (error) => {
  console.error(error.message);
  process.exitCode = 1;
});
server.on('exit', (code, signal) => {
  process.exitCode = code ?? (signal === 'SIGINT' || signal === 'SIGTERM' ? 0 : 1);
});
process.on('SIGINT', () => server.kill('SIGINT'));
process.on('SIGTERM', () => server.kill('SIGTERM'));
