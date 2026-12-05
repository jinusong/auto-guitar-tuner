class GuitarCapture extends AudioWorkletProcessor {
  constructor() {
    super();
    this.samples = new Float32Array(256);
    this.offset = 0;
  }

  process(inputs) {
    const input = inputs[0]?.[0];
    if (!input) return true;
    for (let start = 0; start < input.length;) {
      const count = Math.min(input.length - start, this.samples.length - this.offset);
      this.samples.set(input.subarray(start, start + count), this.offset);
      this.offset += count;
      start += count;
      if (this.offset === this.samples.length) {
        this.port.postMessage(this.samples, [this.samples.buffer]);
        this.samples = new Float32Array(256);
        this.offset = 0;
      }
    }
    return true;
  }
}

registerProcessor('guitar-capture', GuitarCapture);
