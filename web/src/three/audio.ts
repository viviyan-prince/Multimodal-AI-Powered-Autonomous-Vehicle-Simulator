// Real-world procedural vehicle & urban soundscape (100% free Web Audio API, zero external assets/keys).
// Synthesizes RPM-synced engine harmonics, tyre/road friction (with wet-rain boost & brake/corner squeal),
// wind noise, distant city + passing traffic ambience, turn-indicator relay clicks, and suspension thuds.
export interface AudioFrameInput {
  speedMps: number;
  throttle: number;
  brake: number;
  latAcc: number;
  heaveDelta: number;
  indicatorOn: boolean;
  wetness: number;
  nearestTrafficDist: number;
  nearestTrafficSpeed: number;
  ignition: boolean;
  evMode?: boolean;
}

export class SimAudio {
  private ctx: AudioContext | null = null;
  private master: GainNode | null = null;
  private engOsc1: OscillatorNode | null = null;
  private engOsc2: OscillatorNode | null = null;
  private engFilter: BiquadFilterNode | null = null;
  private engGain: GainNode | null = null;
  private tyreFilter: BiquadFilterNode | null = null;
  private tyreGain: GainNode | null = null;
  private windFilter: BiquadFilterNode | null = null;
  private windGain: GainNode | null = null;
  private cityGain: GainNode | null = null;
  private trafficGain: GainNode | null = null;
  private prevInd = false;
  muted = true;
  unlocked = false;

  unlock() {
    if (this.unlocked) {
      if (this.ctx?.state === "suspended") void this.ctx.resume();
      return;
    }
    try {
      const AC = window.AudioContext || (window as unknown as { webkitAudioContext: typeof AudioContext }).webkitAudioContext;
      if (!AC) return;
      const ctx = new AC();
      this.ctx = ctx;

      const master = ctx.createGain();
      master.gain.value = this.muted ? 0 : 0.42;
      master.connect(ctx.destination);
      this.master = master;

      // White/pink noise buffer shared by tyres, wind & city ambience
      const len = ctx.sampleRate * 2;
      const noiseBuf = ctx.createBuffer(1, len, ctx.sampleRate);
      const data = noiseBuf.getChannelData(0);
      let b0 = 0, b1 = 0, b2 = 0;
      for (let i = 0; i < len; i++) {
        const w = Math.random() * 2 - 1;
        b0 = 0.997 * b0 + w * 0.029;
        b1 = 0.985 * b1 + w * 0.032;
        b2 = 0.950 * b2 + w * 0.048;
        data[i] = Math.max(-1, Math.min(1, (b0 + b1 + b2 + w * 0.14) * 1.4));
      }
      const mkLoop = () => {
        const src = ctx.createBufferSource();
        src.buffer = noiseBuf; src.loop = true; src.start();
        return src;
      };

      // 1. Engine (harmonic dual oscillators -> warm lowpass -> gain)
      const osc1 = ctx.createOscillator(); osc1.type = "sawtooth"; osc1.frequency.value = 54;
      const osc2 = ctx.createOscillator(); osc2.type = "triangle"; osc2.frequency.value = 108;
      const engFilter = ctx.createBiquadFilter(); engFilter.type = "lowpass"; engFilter.frequency.value = 260; engFilter.Q.value = 1.8;
      const engGain = ctx.createGain(); engGain.gain.value = 0.0;
      osc1.connect(engFilter); osc2.connect(engFilter); engFilter.connect(engGain); engGain.connect(master);
      osc1.start(); osc2.start();
      this.engOsc1 = osc1; this.engOsc2 = osc2; this.engFilter = engFilter; this.engGain = engGain;

      // 2. Tyre / road surface hiss (boosted on wet tarmac & squeals on hard cornering/braking)
      const tyreSrc = mkLoop();
      const tyreFilter = ctx.createBiquadFilter(); tyreFilter.type = "bandpass"; tyreFilter.frequency.value = 650; tyreFilter.Q.value = 0.9;
      const tyreGain = ctx.createGain(); tyreGain.gain.value = 0;
      tyreSrc.connect(tyreFilter); tyreFilter.connect(tyreGain); tyreGain.connect(master);
      this.tyreFilter = tyreFilter; this.tyreGain = tyreGain;

      // 3. Wind noise (~v^2)
      const windSrc = mkLoop();
      const windFilter = ctx.createBiquadFilter(); windFilter.type = "bandpass"; windFilter.frequency.value = 420; windFilter.Q.value = 0.55;
      const windGain = ctx.createGain(); windGain.gain.value = 0;
      windSrc.connect(windFilter); windFilter.connect(windGain); windGain.connect(master);
      this.windFilter = windFilter; this.windGain = windGain;

      // 4. Distant urban ambience + nearby traffic pass-by swell
      const citySrc = mkLoop();
      const cityFilter = ctx.createBiquadFilter(); cityFilter.type = "lowpass"; cityFilter.frequency.value = 240;
      const cityGain = ctx.createGain(); cityGain.gain.value = 0.06;
      citySrc.connect(cityFilter); cityFilter.connect(cityGain); cityGain.connect(master);
      this.cityGain = cityGain;

      const trSrc = mkLoop();
      const trFilter = ctx.createBiquadFilter(); trFilter.type = "bandpass"; trFilter.frequency.value = 340; trFilter.Q.value = 0.7;
      const trGain = ctx.createGain(); trGain.gain.value = 0;
      trSrc.connect(trFilter); trFilter.connect(trGain); trGain.connect(master);
      this.trafficGain = trGain;

      this.unlocked = true;
    } catch {
      /* Audio unavailable in this environment */
    }
  }

  toggleMute(): boolean {
    this.muted = !this.muted;
    if (this.muted && this.master && this.ctx) this.master.gain.setTargetAtTime(0, this.ctx.currentTime, 0.04);
    else if (!this.muted) {
      this.unlock();
      if (this.master && this.ctx) this.master.gain.setTargetAtTime(0.42, this.ctx.currentTime, 0.04);
    }
    return this.muted;
  }

  horn(seconds = 0.6) {
    if (this.muted) return;
    this.unlock();
    if (!this.ctx || !this.master) return;
    const t0 = this.ctx.currentTime;
    const g = this.ctx.createGain();
    g.gain.value = 0;
    g.connect(this.master);
    g.gain.setTargetAtTime(0.32, t0, 0.01);
    g.gain.setTargetAtTime(0, t0 + seconds, 0.03);
    for (const f of [415, 494]) {
      const o = this.ctx.createOscillator();
      o.type = "sawtooth";
      o.frequency.value = f;
      o.connect(g);
      o.start(t0);
      o.stop(t0 + seconds + 0.15);
    }
  }

  private clickIndicator(on: boolean) {
    if (!this.ctx || !this.master || this.muted) return;
    const t = this.ctx.currentTime;
    const osc = this.ctx.createOscillator();
    const g = this.ctx.createGain();
    osc.type = "square";
    osc.frequency.setValueAtTime(on ? 920 : 680, t);
    g.gain.setValueAtTime(0.08, t);
    g.gain.exponentialRampToValueAtTime(0.0008, t + 0.025);
    osc.connect(g); g.connect(this.master);
    osc.start(t); osc.stop(t + 0.03);
  }

  private thudSuspension(strength: number) {
    if (!this.ctx || !this.master || this.muted) return;
    const t = this.ctx.currentTime;
    const osc = this.ctx.createOscillator();
    const g = this.ctx.createGain();
    osc.type = "sine";
    osc.frequency.setValueAtTime(72, t);
    osc.frequency.exponentialRampToValueAtTime(34, t + 0.09);
    g.gain.setValueAtTime(Math.min(0.14, strength), t);
    g.gain.exponentialRampToValueAtTime(0.001, t + 0.11);
    osc.connect(g); g.connect(this.master);
    osc.start(t); osc.stop(t + 0.12);
  }

  update(f: AudioFrameInput) {
    if (!this.unlocked || !this.ctx || !this.master || this.muted) return;
    const t = this.ctx.currentTime;
    const kmh = Math.abs(f.speedMps) * 3.6;

    // 6-speed auto virtual RPM
    const gears = [22, 42, 68, 96, 128, 165];
    const gMax = gears.find((g) => kmh < g) ?? 165;
    const gMin = gears[Math.max(0, gears.indexOf(gMax) - 1)] * 0.55;
    const ratio = f.ignition ? Math.max(0, Math.min(1, (kmh - (gMax === 22 ? 0 : gMin)) / Math.max(12, gMax - gMin))) : 0;
    const rpm = f.ignition ? 820 + ratio * 4200 + f.throttle * 750 : 0;

    if (this.engOsc1 && this.engOsc2 && this.engFilter && this.engGain) {
      if (f.evMode) {
        // Electric drive inverter hum: smooth pitch proportional to speed & load, no combustion gear shifts
        const fBase = 75 + kmh * 4.4;
        const active = f.ignition && (kmh > 0.4 || f.throttle > 0.05);
        this.engOsc1.type = "sine";
        this.engOsc2.type = "triangle";
        this.engOsc1.frequency.setTargetAtTime(fBase, t, 0.06);
        this.engOsc2.frequency.setTargetAtTime(fBase * 2.02, t, 0.06);
        this.engFilter.frequency.setTargetAtTime(360 + kmh * 14 + f.throttle * 420, t, 0.07);
        this.engGain.gain.setTargetAtTime(active ? 0.018 + Math.min(1, kmh / 90) * 0.022 + f.throttle * 0.028 : 0, t, 0.08);
      } else {
        this.engOsc1.type = "sawtooth";
        this.engOsc2.type = "triangle";
        const f0 = Math.max(36, rpm / 26);
        this.engOsc1.frequency.setTargetAtTime(f0, t, 0.06);
        this.engOsc2.frequency.setTargetAtTime(f0 * 1.98, t, 0.06);
        this.engFilter.frequency.setTargetAtTime(220 + rpm * 0.14 + f.throttle * 360, t, 0.07);
        this.engGain.gain.setTargetAtTime(f.ignition ? 0.055 + f.throttle * 0.075 : 0, t, 0.08);
      }
    }

    if (this.tyreFilter && this.tyreGain) {
      const scrub = Math.max(0, Math.abs(f.latAcc) - 4.2) * 0.12 + (f.brake > 0.55 && kmh > 18 ? 0.15 : 0);
      const wetBoost = 1 + f.wetness * 1.35;
      this.tyreFilter.frequency.setTargetAtTime(scrub > 0.05 ? 1650 : 520 + kmh * 6 + f.wetness * 550, t, 0.06);
      this.tyreFilter.Q.setTargetAtTime(scrub > 0.05 ? 6.5 : 0.85, t, 0.05);
      this.tyreGain.gain.setTargetAtTime(Math.min(0.26, (Math.min(1, kmh / 95) * 0.095 + scrub * 0.12) * wetBoost), t, 0.06);
    }

    if (this.windFilter && this.windGain) {
      const w = Math.min(1, (kmh / 130) ** 2);
      this.windFilter.frequency.setTargetAtTime(320 + kmh * 4.5, t, 0.08);
      this.windGain.gain.setTargetAtTime(w * 0.14, t, 0.08);
    }

    if (this.cityGain) this.cityGain.gain.setTargetAtTime(0.045 + f.wetness * 0.04, t, 0.2);

    if (this.trafficGain) {
      const prox = Math.max(0, 1 - f.nearestTrafficDist / 24);
      const rel = Math.min(1, f.nearestTrafficSpeed / 14 + 0.2);
      this.trafficGain.gain.setTargetAtTime(prox * prox * rel * 0.14, t, 0.08);
    }

    if (f.indicatorOn !== this.prevInd) {
      this.prevInd = f.indicatorOn;
      this.clickIndicator(f.indicatorOn);
    }

    if (Math.abs(f.heaveDelta) > 0.008 && kmh > 10) {
      this.thudSuspension(Math.abs(f.heaveDelta) * 5.0);
    }
  }
}
