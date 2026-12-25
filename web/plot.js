// Small canvas plotting helpers: one time axis, one value axis, lines, a band and markers.

const PAD = { left: 46, right: 8, top: 6, bottom: 32 };

// Fixed-width rows of doubles that grow as the flight runs.
export class Rows {
  constructor(width) { this.width = width; this.length = 0; this.data = new Float64Array(width * 1024); }
  push(values) {
    if ((this.length + 1) * this.width > this.data.length) {
      const bigger = new Float64Array(this.data.length * 2);
      bigger.set(this.data);
      this.data = bigger;
    }
    this.data.set(values, this.length++ * this.width);
  }
  at(row, column) { return this.data[row * this.width + column]; }
  // First row whose `column` is at least `value`. The column must be sorted.
  search(column, value) {
    let lo = 0, hi = this.length;
    while (lo < hi) { const mid = (lo + hi) >> 1; if (this.at(mid, column) < value) lo = mid + 1; else hi = mid; }
    return lo;
  }
}

export function niceStep(span, count) {
  const raw = span / count, power = 10 ** Math.floor(Math.log10(raw)), f = raw / power;
  return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10) * power;
}

export class Plot {
  constructor(canvas) { this.canvas = canvas; this.ctx = canvas.getContext("2d"); }

  // yRange is [min, max], or null for a strip with only a time axis.
  begin(theme, xRange, yRange) {
    const { canvas, ctx } = this;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    Object.assign(this, { theme, x0: xRange[0], x1: xRange[1], left: PAD.left, right: w - PAD.right,
      top: PAD.top, bottom: h - PAD.bottom });
    ctx.font = "11px system-ui, sans-serif";
    ctx.lineWidth = 1;
    ctx.fillStyle = theme.muted;

    if (yRange) {
      const step = niceStep(yRange[1] - yRange[0], Math.max(2, (this.bottom - this.top) / 34));
      this.y0 = Math.floor(yRange[0] / step + 1e-9) * step;
      this.y1 = Math.ceil(yRange[1] / step - 1e-9) * step;
      const digits = Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      for (let k = 0; k <= Math.round((this.y1 - this.y0) / step); k++) {
        const v = this.y0 + k * step, y = Math.round(this.Y(v)) + 0.5;
        ctx.strokeStyle = Math.abs(v) < step / 2 ? theme.muted : theme.grid;
        this.segment(this.left, y, this.right, y);
        ctx.fillText((Math.abs(v) < step / 2 ? 0 : v).toFixed(digits).replace("-", "\u2212"), this.left - 6, y);
      }
    }
    const step = niceStep(this.x1 - this.x0, Math.max(3, (this.right - this.left) / 70));
    ctx.textBaseline = "top";
    ctx.textAlign = "center";
    ctx.strokeStyle = theme.grid;
    for (let v = Math.ceil(this.x0 / step - 1e-9) * step; v <= this.x1 + 1e-9; v += step) {
      const x = Math.round(this.X(v)) + 0.5;
      this.segment(x, this.top, x, this.bottom + 3);
      const label = String(Math.round(v * 10) / 10);
      ctx.fillText(label, Math.min(x, this.right - ctx.measureText(label).width / 2 + 6), this.bottom + 5);
    }
    ctx.textAlign = "right";
    ctx.fillText("time, s", this.right, this.bottom + 18);
    ctx.save();
    ctx.beginPath();
    ctx.rect(this.left, this.top - 2, this.right - this.left, this.bottom - this.top + 4);
    ctx.clip();
  }
  end() { this.ctx.restore(); }

  X(t) { return this.left + (t - this.x0) / (this.x1 - this.x0) * (this.right - this.left); }
  Y(v) { return this.bottom - (v - this.y0) / (this.y1 - this.y0) * (this.bottom - this.top); }
  timeAt(clientX) {
    const x = clientX - this.canvas.getBoundingClientRect().left;
    return this.x0 + (x - this.left) / (this.right - this.left) * (this.x1 - this.x0);
  }
  segment(xa, ya, xb, yb) {
    const { ctx } = this;
    ctx.beginPath();
    ctx.moveTo(xa, ya);
    ctx.lineTo(xb, yb);
    ctx.stroke();
  }

  // Joins the points of rows [from, to). Points that share a pixel column are reduced to their
  // lowest and highest value, so short spikes stay visible. NaN breaks the line.
  line(rows, from, to, xColumn, value, style) {
    const { ctx } = this;
    ctx.beginPath();
    let pen = false, column = null, lo = 0, hi = 0, last = 0;
    const flush = () => {
      if (column === null) return;
      if (!pen) ctx.moveTo(column, this.Y(lo)); else ctx.lineTo(column, this.Y(lo));
      if (hi !== lo) ctx.lineTo(column, this.Y(hi));
      if (last !== hi) ctx.lineTo(column, this.Y(last));
      pen = true;
      column = null;
    };
    for (let i = from; i < to; i++) {
      const v = value(i);
      if (Number.isNaN(v)) { flush(); pen = false; continue; }
      const x = Math.round(this.X(rows.at(i, xColumn)) * 2) / 2;
      if (x === column) { lo = Math.min(lo, v); hi = Math.max(hi, v); last = v; continue; }
      flush();
      column = x;
      lo = hi = last = v;
    }
    flush();
    ctx.strokeStyle = style.color;
    ctx.lineWidth = style.width;
    ctx.lineJoin = "round";
    ctx.setLineDash(style.dash ?? []);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  band(rows, from, to, xColumn, middle, half, color) {
    if (to - from < 2) return;
    const { ctx } = this;
    const stride = Math.max(1, Math.floor((to - from) / (this.right - this.left)));
    const points = [];
    for (let i = from; i < to; i += stride) if (!Number.isNaN(middle(i))) points.push(i);
    ctx.beginPath();
    for (const i of points) ctx.lineTo(this.X(rows.at(i, xColumn)), this.Y(middle(i) + half(i)));
    for (const i of points.reverse()) ctx.lineTo(this.X(rows.at(i, xColumn)), this.Y(middle(i) - half(i)));
    ctx.fillStyle = color;
    ctx.fill();
  }

  // Thins crowded markers by a power of two, so the ones that stay do not jump about.
  markers(rows, from, to, xColumn, value, shape, color) {
    const { ctx } = this;
    let stride = 1;
    while ((to - from) / stride > (this.right - this.left) / (shape === "square" ? 2 : 6)) stride *= 2;
    ctx.fillStyle = color;
    for (let i = Math.ceil(from / stride) * stride; i < to; i += stride) {
      const v = value(i);
      if (!(v >= this.y0 && v <= this.y1)) continue;
      const x = this.X(rows.at(i, xColumn)), y = this.Y(v);
      if (shape === "square") ctx.fillRect(x - 1.25, y - 1.25, 2.5, 2.5);
      else { ctx.fillRect(x - 3.5, y - 0.6, 7, 1.2); ctx.fillRect(x - 0.6, y - 3.5, 1.2, 7); }
    }
  }

  cursor(t) {
    const x = Math.round(this.X(t)) + 0.5;
    this.ctx.lineWidth = 1;
    this.ctx.strokeStyle = this.theme.ink;
    this.segment(x, this.top, x, this.bottom);
  }
}
