export class EspClient {
  constructor() {
    this.baseUrl = '';
    this.enabled = false;
    this.timer = null;
    this.inFlight = false;
    this.lastData = null;
    this.connected = false;
    this.onData = null;
  }

  setBaseUrl(url) {
    this.baseUrl = (url || '').trim().replace(/\/+$/, '');
  }

  apiPath(path) {
    return this.baseUrl ? `${this.baseUrl}${path}` : path;
  }

  start(onData) {
    this.onData = onData;
    this.enabled = true;
    if (this.timer) clearInterval(this.timer);
    this.poll();
    this.timer = setInterval(() => this.poll(), 50); /* 20 Hz */
  }

  stop() {
    this.enabled = false;
    if (this.timer) {
      clearInterval(this.timer);
      this.timer = null;
    }
  }

  async poll() {
    if (!this.enabled || this.inFlight) return;
    this.inFlight = true;
    const ctrl = new AbortController();
    const tid = setTimeout(() => ctrl.abort(), 1200);
    try {
      const res = await fetch(this.apiPath('/api/status'), {
        cache: 'no-store',
        signal: ctrl.signal,
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const data = await res.json();
      this.connected = true;
      this.lastData = data;
      if (this.onData) this.onData(data, true);
    } catch {
      this.connected = false;
      if (this.onData) this.onData({ online: false }, false);
    } finally {
      clearTimeout(tid);
      this.inFlight = false;
    }
  }

  async sendPost(path) {
    const res = await fetch(this.apiPath(path), { method: 'POST' });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.json().catch(() => ({ ok: true }));
  }

  setCarMode(car) {
    return this.sendPost(`/api/mode?car=${car}`);
  }

  requestStart() {
    return this.sendPost('/api/start');
  }

  requestReset() {
    return this.sendPost('/api/reset');
  }

  requestEstop() {
    return this.sendPost('/api/estop');
  }
}
