class GuitarCapture extends AudioWorkletProcessor {
  constructor() {
    super();
    this.channels = [];
    this.offset = 0;
    this.generation = 0;
    this.port.onmessage = event => {
      if (event.data?.type !== 'reset') return;
      this.generation = event.data.generation;
      this.offset = 0;
    };
  }

  process(inputs) {
    const input = inputs[0];
    if (!input?.length || !input[0].length) return true;
    if (this.channels.length !== input.length) {
      this.channels = input.map(() => new Float32Array(256));
      this.offset = 0;
    }
    for (let start = 0; start < input[0].length;) {
      if (!this.offset) this.firstFrame = currentFrame + start;
      const count = Math.min(input[0].length - start, 256 - this.offset);
      for (let channel = 0; channel < input.length; channel++) {
        this.channels[channel].set(input[channel].subarray(start, start + count), this.offset);
      }
      this.offset += count;
      start += count;
      if (this.offset === 256) {
        this.port.postMessage({
          channels: this.channels, firstFrame: this.firstFrame, generation: this.generation,
        }, this.channels.map(channel => channel.buffer));
        this.channels = input.map(() => new Float32Array(256));
        this.offset = 0;
      }
    }
    return true;
  }
}

registerProcessor('guitar-capture', GuitarCapture);
