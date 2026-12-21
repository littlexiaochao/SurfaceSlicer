import { buildRibbonArrays } from './path_ribbon.js';

function aborted() {
  return new DOMException('后台路径层加载已取消。', 'AbortError');
}

function failure(message, status) {
  const error = new Error(message || `HTTP ${status}`);
  if (status !== undefined) error.status = status;
  return error;
}

export class PathLayerWorkerPool {
  constructor(size = 2) {
    this.size = Math.max(1, size);
    this.slots = [];
    this.queue = [];
    this.pending = new Map();
    this.nextId = 1;
    this.supported = typeof Worker !== 'undefined';
    if (this.supported) {
      for (let i = 0; i < this.size; i += 1) this.spawn(i);
    }
  }

  spawn(index) {
    const worker = new Worker(new URL('./path_layer_worker.js', import.meta.url), {
      type: 'module',
    });
    const slot = { worker, busy: false, job: null };
    worker.onmessage = (event) => this.receive(slot, event.data);
    worker.onerror = () => {
      const job = slot.job;
      if (job) {
        this.pending.delete(job.id);
        this.finish(job, 'reject', failure('后台路径 Worker 异常退出。'));
      }
      slot.job = null;
      slot.busy = false;
      worker.terminate();
      this.spawn(index);
      this.dispatch();
    };
    this.slots[index] = slot;
  }

  finish(job, action, value) {
    if (job.settled) return;
    job.settled = true;
    job.signal?.removeEventListener('abort', job.onAbort);
    job[action](value);
  }

  load(url, signal) {
    if (!this.supported) return this.loadWithoutWorker(url, signal);
    return new Promise((resolve, reject) => {
      if (signal?.aborted) {
        reject(aborted());
        return;
      }
      const job = {
        id: this.nextId++,
        url,
        signal,
        resolve,
        reject,
        settled: false,
        cancelled: false,
        slot: null,
      };
      job.onAbort = () => {
        job.cancelled = true;
        if (job.slot) {
          job.slot.worker.postMessage({ type: 'cancel', id: job.id });
        } else {
          const index = this.queue.indexOf(job);
          if (index >= 0) this.queue.splice(index, 1);
        }
        this.finish(job, 'reject', aborted());
      };
      signal?.addEventListener('abort', job.onAbort, { once: true });
      this.queue.push(job);
      this.dispatch();
    });
  }

  dispatch() {
    if (!this.supported) return;
    for (const slot of this.slots) {
      if (slot.busy) continue;
      while (this.queue.length) {
        const job = this.queue.shift();
        if (job.cancelled || job.settled) continue;
        slot.busy = true;
        slot.job = job;
        job.slot = slot;
        this.pending.set(job.id, job);
        slot.worker.postMessage({ type: 'load', id: job.id, url: job.url });
        break;
      }
    }
  }

  receive(slot, message) {
    const job = slot.job;
    if (job) {
      this.pending.delete(job.id);
      if (job.cancelled || message.cancelled) {
        this.finish(job, 'reject', aborted());
      } else if (message.ok) {
        this.finish(job, 'resolve', message);
      } else {
        this.finish(job, 'reject', failure(message.error, message.status));
      }
    }
    slot.job = null;
    slot.busy = false;
    this.dispatch();
  }

  async loadWithoutWorker(url, signal) {
    try {
      const response = await fetch(url, { signal });
      const payload = await response.json();
      if (!response.ok) throw failure(payload.error, response.status);
      if (!Array.isArray(payload.paths)) throw new Error('返回的路径层无效。');
      const ribbon = buildRibbonArrays(payload);
      return {
        ok: true,
        layer: payload.layer,
        count: ribbon.count,
        bounds: ribbon.bounds,
        matrices: ribbon.matrices.buffer,
        colors: ribbon.colors.buffer,
      };
    } catch (error) {
      if (error?.name === 'AbortError') throw error;
      throw failure(error?.message);
    }
  }
}
