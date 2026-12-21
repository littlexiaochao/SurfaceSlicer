import { buildRibbonArrays } from './path_ribbon.js';

const controllers = new Map();

self.onmessage = async (event) => {
  const message = event.data;
  if (!message || typeof message !== 'object') return;
  if (message.type === 'cancel') {
    controllers.get(message.id)?.abort();
    return;
  }
  if (message.type !== 'load') return;

  const { id, url } = message;
  const controller = new AbortController();
  controllers.set(id, controller);
  try {
    const response = await fetch(url, { signal: controller.signal });
    const payload = await response.json();
    if (!response.ok) {
      self.postMessage({
        type: 'result',
        id,
        ok: false,
        status: response.status,
        error: payload.error || `HTTP ${response.status}`,
      });
      return;
    }
    if (!Array.isArray(payload.paths)) throw new Error('返回的路径层无效。');
    const ribbon = buildRibbonArrays(payload);
    self.postMessage({
      type: 'result',
      id,
      ok: true,
      layer: payload.layer,
      count: ribbon.count,
      bounds: ribbon.bounds,
      matrices: ribbon.matrices.buffer,
      colors: ribbon.colors.buffer,
    }, [ribbon.matrices.buffer, ribbon.colors.buffer]);
  } catch (error) {
    if (error?.name === 'AbortError') {
      self.postMessage({ type: 'result', id, cancelled: true });
    } else {
      self.postMessage({
        type: 'result',
        id,
        ok: false,
        error: error?.message || '后台路径层加载失败。',
      });
    }
  } finally {
    controllers.delete(id);
  }
};
