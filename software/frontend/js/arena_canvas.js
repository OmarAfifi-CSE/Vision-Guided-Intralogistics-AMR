/**
 * ==============================================================================
 * VISION-GUIDED-INTRALOGISTICS-AMR ARENA CANVAS CONTROLLER
 * High-precision HTML5 Optical HUD & Interactive Warehouse Floor Map
 * ==============================================================================
 */

class ArenaCanvas {
  constructor(canvasId, options = {}) {
    this.canvas = document.getElementById(canvasId);
    this.ctx = this.canvas ? this.canvas.getContext('2d') : null;
    this.onError = typeof options.onError === 'function' ? options.onError : () => {};

    // Internal logical coordinate resolution matches backend VisionEngine (960x640)
    this.width = 960;
    this.height = 640;

    // Live WebSocket telemetry snapshot
    this.state = null;

    // Pointer-safe single-touch/mouse drag state
    this.activePointerId = null;
    this.draggingBay = null;
    this.dragStartClient = null;
    this.dragMoved = false;
    this.dragCurrentPos = null;
    this.dragOffset = { x: 0, y: 0 };
    this.hoveredBay = null;

    // Optimistic locks prevent 30Hz WS frames from reverting dropped bays mid-POST
    this.optimisticPositions = {};
    this.optimisticTimers = {};

    // Reduced-motion awareness
    this.reducedMotionQuery = window.matchMedia('(prefers-reduced-motion: reduce)');
    this.prefersReducedMotion = this.reducedMotionQuery.matches;
    if (this.reducedMotionQuery.addEventListener) {
      this.reducedMotionQuery.addEventListener('change', (e) => {
        this.prefersReducedMotion = e.matches;
      });
    }

    // Console palette tokens for canvas drawing (graphite, cool blue, amber, ok, bad)
    this.colors = {
      surface: 'rgba(24, 27, 32, 0.86)',
      surfaceHover: 'rgba(34, 38, 46, 0.92)',
      surfaceActive: 'rgba(34, 52, 74, 0.86)',
      surfaceDrag: 'rgba(64, 50, 26, 0.88)',
      pillBg: 'rgba(18, 20, 25, 0.94)',
      rule: 'rgba(130, 140, 155, 0.38)',
      ruleStrong: 'rgba(170, 180, 195, 0.62)',
      ink: '#eef0f4',
      muted: '#a4aab6',
      cool: '#7bb5f2',
      coolSoft: 'rgba(123, 181, 242, 0.32)',
      accent: '#e8ba50',
      accentSoft: 'rgba(232, 186, 80, 0.30)',
      ok: '#5ec985',
      okSoft: 'rgba(94, 201, 133, 0.32)',
      bad: '#e56f5d',
      badSoft: 'rgba(229, 111, 93, 0.32)',
      darkInk: '#161920'
    };

    this.pulsePhase = 0;

    if (this.canvas && this.ctx) {
      this.initEvents();
      this.startAnimationLoop();
    }
  }

  updateState(newState) {
    const now = Date.now();

    if (newState.arena_w && newState.arena_h) {
      this.width = newState.arena_w;
      this.height = newState.arena_h;
    }

    if (newState.bays) {
      for (const [name, expireTime] of Object.entries(this.optimisticTimers)) {
        if (now < expireTime && this.optimisticPositions[name]) {
          if (newState.bays[name]) {
            newState.bays[name].screen_pos = [...this.optimisticPositions[name]];
          }
        } else {
          delete this.optimisticTimers[name];
          delete this.optimisticPositions[name];
        }
      }

      if (this.draggingBay && this.dragCurrentPos && newState.bays[this.draggingBay]) {
        newState.bays[this.draggingBay].screen_pos = [...this.dragCurrentPos];
      }
    }

    this.state = newState;
  }

  getCanvasCoords(e) {
    const rect = this.canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) {
      return { x: 0, y: 0 };
    }
    const scaleX = this.width / rect.width;
    const scaleY = this.height / rect.height;
    return {
      x: Math.round((e.clientX - rect.left) * scaleX),
      y: Math.round((e.clientY - rect.top) * scaleY)
    };
  }

  initEvents() {
    this.canvas.addEventListener('pointerdown', (e) => this.handlePointerDown(e));
    this.canvas.addEventListener('pointermove', (e) => this.handlePointerMove(e));
    this.canvas.addEventListener('pointerup', (e) => this.handlePointerUp(e));
    this.canvas.addEventListener('pointercancel', (e) => this.cancelActiveDrag(e));
    this.canvas.addEventListener('lostpointercapture', (e) => this.cancelActiveDrag(e));
    this.canvas.addEventListener('contextmenu', (e) => this.handleContextMenu(e));
    this.canvas.addEventListener('pointerleave', () => {
      if (!this.draggingBay) {
        this.hoveredBay = null;
        this.canvas.style.cursor = 'crosshair';
      }
    });
    window.addEventListener('blur', () => this.cancelActiveDrag());
  }

  getBayDisplayText(name, bay, isDragging, bx, by) {
    let displayTitle = name;
    if (name.includes('(') && name.includes(')')) {
      displayTitle = name.split('(')[0].trim() || name;
    }
    let displaySub = (bay && bay.label) ? bay.label : `(${bx}, ${by})`;
    if (isDragging) {
      displaySub = `${bx}, ${by}`;
    }
    return { displayTitle, displaySub };
  }

  computeBayBox(title, subtitle) {
    this.ctx.font = '500 12px "Host Grotesk", system-ui, sans-serif';
    const titleW = this.ctx.measureText(this.truncateText(title, 146)).width;
    this.ctx.font = '400 10px "Atkinson Hyperlegible Mono", monospace';
    const subW = this.ctx.measureText(this.truncateText(subtitle || '', 146)).width;
    const boxW = Math.max(98, Math.min(168, Math.ceil(Math.max(titleW, subW)) + 24));
    const boxH = 58;
    return { boxW, boxH };
  }

  truncateText(text, maxWidthPx) {
    if (!text) return '';
    if (this.ctx.measureText(text).width <= maxWidthPx) return text;
    let out = text;
    while (out.length > 1 && this.ctx.measureText(out + '…').width > maxWidthPx) {
      out = out.slice(0, -1);
    }
    return out + '…';
  }

  getBayPos(name) {
    if (!this.state || !this.state.bays || !this.state.bays[name]) return null;
    if (this.draggingBay === name && this.dragCurrentPos) {
      return [this.dragCurrentPos[0], this.dragCurrentPos[1]];
    }
    if (this.optimisticPositions[name]) {
      return [this.optimisticPositions[name][0], this.optimisticPositions[name][1]];
    }
    return [this.state.bays[name].screen_pos[0], this.state.bays[name].screen_pos[1]];
  }

  getBayAt(x, y) {
    if (!this.state || !this.state.bays) return null;
    const entries = Object.entries(this.state.bays).reverse();
    for (const [name, bay] of entries) {
      const pos = this.getBayPos(name);
      if (!pos) continue;
      const [bx, by] = pos;
      const isDragging = this.draggingBay === name && this.dragMoved;
      const { displayTitle, displaySub } = this.getBayDisplayText(name, bay, isDragging, bx, by);
      const { boxW, boxH } = this.computeBayBox(displayTitle, displaySub);
      const halfW = boxW / 2;
      const halfH = boxH / 2;
      if (x >= bx - halfW && x <= bx + halfW && y >= by - halfH && y <= by + halfH) {
        return { name, bay, bx, by };
      }
    }
    return null;
  }

  handlePointerDown(e) {
    if (e.button !== 0 && e.pointerType === 'mouse') return;
    // Ignore secondary touches while an active drag is in progress
    if (this.activePointerId !== null) return;

    const { x, y } = this.getCanvasCoords(e);
    if (x < 0 || x > this.width || y < 0 || y > this.height) return;

    const hit = this.getBayAt(x, y);
    if (hit) {
      this.activePointerId = e.pointerId;
      this.draggingBay = hit.name;
      this.dragStartClient = { x: e.clientX, y: e.clientY };
      this.dragMoved = false;
      this.dragCurrentPos = [hit.bx, hit.by];
      this.dragOffset = { x: x - hit.bx, y: y - hit.by };
      this.canvas.style.cursor = 'grabbing';

      try {
        this.canvas.setPointerCapture(e.pointerId);
      } catch (_) {}

      fetch(`/api/select_station?name=${encodeURIComponent(hit.name)}`, { method: 'POST' })
        .then((res) => {
          if (!res.ok) throw new Error(`Station selection failed (${res.status}).`);
        })
        .catch((err) => this.onError(err.message || 'Could not select docking station.'));
    } else {
      this.setCustomWaypoint(x, y);
    }
  }

  handlePointerMove(e) {
    const { x, y } = this.getCanvasCoords(e);

    if (this.draggingBay && e.pointerId === this.activePointerId) {
      if (!this.dragMoved && this.dragStartClient) {
        const moveDist = Math.hypot(
          e.clientX - this.dragStartClient.x,
          e.clientY - this.dragStartClient.y
        );
        if (moveDist >= 4) {
          this.dragMoved = true;
        }
      }

      if (this.dragMoved) {
        const newX = Math.round(x - this.dragOffset.x);
        const newY = Math.round(y - this.dragOffset.y);
        const clampedX = Math.max(52, Math.min(this.width - 52, newX));
        const clampedY = Math.max(36, Math.min(this.height - 36, newY));
        this.dragCurrentPos = [clampedX, clampedY];

        if (this.state && this.state.bays && this.state.bays[this.draggingBay]) {
          this.state.bays[this.draggingBay].screen_pos = [clampedX, clampedY];
        }
      }

      this.canvas.style.cursor = 'grabbing';
      return;
    }

    if (this.activePointerId !== null) return;

    if (x >= 0 && x <= this.width && y >= 0 && y <= this.height) {
      const hit = this.getBayAt(x, y);
      if (hit) {
        this.hoveredBay = hit.name;
        this.canvas.style.cursor = 'grab';
      } else {
        this.hoveredBay = null;
        this.canvas.style.cursor = 'crosshair';
      }
    } else {
      this.hoveredBay = null;
    }
  }

  handlePointerUp(e) {
    if (e.pointerId !== this.activePointerId) return;

    const bayName = this.draggingBay;
    const didMove = this.dragMoved;
    const finalPos = this.dragCurrentPos ? [this.dragCurrentPos[0], this.dragCurrentPos[1]] : null;

    this.releasePointerState(e.pointerId);

    if (bayName && didMove && finalPos) {
      this.optimisticPositions[bayName] = finalPos;
      this.optimisticTimers[bayName] = Date.now() + 1500;

      if (this.state && this.state.bays && this.state.bays[bayName]) {
        this.state.bays[bayName].screen_pos = [...finalPos];
      }

      fetch('/api/update_bay_pos', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          name: bayName,
          screen_x: finalPos[0],
          screen_y: finalPos[1]
        })
      })
        .then(async (res) => {
          const payload = await res.json().catch(() => ({}));
          if (!res.ok || payload.status !== 'ok') {
            throw new Error(payload.message || 'Could not save bay coordinates.');
          }
        })
        .catch((err) => {
          delete this.optimisticPositions[bayName];
          delete this.optimisticTimers[bayName];
          this.onError(err.message || 'Failed to update bay position.');
        });
    }
  }

  cancelActiveDrag(e) {
    if (e && e.pointerId !== undefined && e.pointerId !== this.activePointerId) return;
    const pointerId = this.activePointerId;
    this.releasePointerState(pointerId);
  }

  releasePointerState(pointerId) {
    if (pointerId !== null && pointerId !== undefined) {
      try {
        if (this.canvas.hasPointerCapture(pointerId)) {
          this.canvas.releasePointerCapture(pointerId);
        }
      } catch (_) {}
    }
    this.activePointerId = null;
    this.draggingBay = null;
    this.dragStartClient = null;
    this.dragMoved = false;
    this.dragCurrentPos = null;
    this.canvas.style.cursor = this.hoveredBay ? 'grab' : 'crosshair';
  }

  handleContextMenu(e) {
    e.preventDefault();
    const { x, y } = this.getCanvasCoords(e);
    if (x < 0 || x > this.width || y < 0 || y > this.height) return;
    this.toggleObstacleZone(x, y);
  }

  toggleObstacleZone(x, y) {
    const cx = Math.max(20, Math.min(this.width - 20, x));
    const cy = Math.max(20, Math.min(this.height - 20, y));
    fetch('/api/obstacle_zone', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ screen_x: cx, screen_y: cy })
    })
      .then(async (res) => {
        const payload = await res.json().catch(() => ({}));
        if (!res.ok || payload.status !== 'ok') {
          throw new Error(payload.message || 'Could not update obstacle zone.');
        }
      })
      .catch((err) => this.onError(err.message || 'Failed to toggle obstacle zone.'));
  }

  setCustomWaypoint(x, y) {
    const cx = Math.max(20, Math.min(this.width - 20, x));
    const cy = Math.max(20, Math.min(this.height - 20, y));
    fetch('/api/custom_waypoint', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ screen_x: cx, screen_y: cy })
    })
      .then(async (res) => {
        const payload = await res.json().catch(() => ({}));
        if (!res.ok || payload.status !== 'ok') {
          throw new Error(payload.message || 'Could not place floor waypoint.');
        }
      })
      .catch((err) => this.onError(err.message || 'Failed to set custom waypoint.'));
  }

  startAnimationLoop() {
    const render = () => {
      if (!this.prefersReducedMotion) {
        this.pulsePhase = (this.pulsePhase + 0.04) % (Math.PI * 2);
      }
      this.draw();
      requestAnimationFrame(render);
    };
    requestAnimationFrame(render);
  }

  draw() {
    this.ctx.clearRect(0, 0, this.width, this.height);
    if (!this.state) return;

    this.drawGroundAnchor();
    this.drawTourLegs();
    this.drawObstacles();
    this.drawBays();
    this.drawCustomWaypoint();
    this.drawRover();
    this.drawActiveVector();
  }

  drawGroundAnchor() {
    if (!this.state.anchor_locked || !this.state.anchor_screen_pos) return;
    const [ax, ay] = this.state.anchor_screen_pos;
    const angle = this.state.anchor_screen_angle || 0;
    const rad = (angle * Math.PI) / 180;

    this.ctx.save();
    this.ctx.translate(ax, ay);
    this.ctx.rotate(rad);

    const axisLen = 42;
    this.ctx.lineWidth = 2;

    // X Axis
    this.ctx.beginPath();
    this.ctx.moveTo(0, 0);
    this.ctx.lineTo(axisLen, 0);
    this.ctx.strokeStyle = this.colors.bad;
    this.ctx.stroke();

    // Y Axis
    this.ctx.beginPath();
    this.ctx.moveTo(0, 0);
    this.ctx.lineTo(0, axisLen);
    this.ctx.strokeStyle = this.colors.ok;
    this.ctx.stroke();

    // Origin Node
    this.ctx.beginPath();
    this.ctx.arc(0, 0, 4, 0, Math.PI * 2);
    this.ctx.fillStyle = this.colors.cool;
    this.ctx.fill();

    this.ctx.restore();

    this.drawTagPill('Anchor 0', ax, Math.max(18, ay - 16), this.colors.cool, this.colors.coolSoft);
  }

  drawTourLegs() {
    if (!this.state.is_route_active || !this.state.route_queue || this.state.route_queue.length < 2) {
      return;
    }
    const queue = this.state.route_queue;
    const curIdx = this.state.route_index || 0;

    this.ctx.save();
    for (let i = 0; i < queue.length - 1; i++) {
      const p1 = this.getBayPos(queue[i]);
      const p2 = this.getBayPos(queue[i + 1]);
      if (!p1 || !p2) continue;

      this.ctx.beginPath();
      this.ctx.moveTo(p1[0], p1[1]);
      this.ctx.lineTo(p2[0], p2[1]);

      if (i < curIdx - 1) {
        this.ctx.strokeStyle = this.colors.okSoft;
        this.ctx.setLineDash([4, 4]);
        this.ctx.lineWidth = 1.5;
      } else if (curIdx > 0 && i === curIdx - 1) {
        this.ctx.strokeStyle = this.colors.coolSoft;
        this.ctx.setLineDash([6, 5]);
        this.ctx.lineWidth = 2;
      } else {
        this.ctx.strokeStyle = this.colors.rule;
        this.ctx.setLineDash([3, 6]);
        this.ctx.lineWidth = 1;
      }
      this.ctx.stroke();
    }
    this.ctx.restore();
  }

  drawBays() {
    if (!this.state.bays) return;

    for (const [name, bay] of Object.entries(this.state.bays)) {
      const pos = this.getBayPos(name);
      if (!pos) continue;
      const [bx, by] = pos;

      const isActive = (
        this.state.active_station === name &&
        !this.state.custom_waypoint &&
        this.state.has_target
      );
      const isHovered = this.hoveredBay === name;
      const isDragging = this.draggingBay === name && this.dragMoved;

      const { displayTitle, displaySub } = this.getBayDisplayText(name, bay, isDragging, bx, by);
      const { boxW, boxH } = this.computeBayBox(displayTitle, displaySub);
      const halfW = boxW / 2;
      const halfH = boxH / 2;

      this.ctx.save();

      // Surface fill & hairline border
      if (isDragging) {
        this.ctx.fillStyle = this.colors.surfaceDrag;
        this.ctx.strokeStyle = this.colors.accent;
        this.ctx.lineWidth = 1.5;
      } else if (isActive) {
        this.ctx.fillStyle = this.colors.surfaceActive;
        this.ctx.strokeStyle = this.colors.cool;
        this.ctx.lineWidth = 1.5;
      } else if (isHovered) {
        this.ctx.fillStyle = this.colors.surfaceHover;
        this.ctx.strokeStyle = this.colors.ruleStrong;
        this.ctx.lineWidth = 1;
      } else {
        this.ctx.fillStyle = this.colors.surface;
        this.ctx.strokeStyle = this.colors.rule;
        this.ctx.lineWidth = 1;
      }

      this.ctx.beginPath();
      this.ctx.roundRect(bx - halfW, by - halfH, boxW, boxH, 6);
      this.ctx.fill();
      this.ctx.stroke();

      // Subtle Corner Registration Ticks
      const tick = 7;
      this.ctx.strokeStyle = isDragging
        ? this.colors.accent
        : (isActive ? this.colors.cool : this.colors.ruleStrong);
      this.ctx.lineWidth = 1.5;

      // Top-left & bottom-right L-ticks
      this.ctx.beginPath();
      this.ctx.moveTo(bx - halfW, by - halfH + tick);
      this.ctx.lineTo(bx - halfW, by - halfH);
      this.ctx.lineTo(bx - halfW + tick, by - halfH);
      this.ctx.moveTo(bx + halfW, by + halfH - tick);
      this.ctx.lineTo(bx + halfW, by + halfH);
      this.ctx.lineTo(bx + halfW - tick, by + halfH);
      this.ctx.stroke();

      // Title (clipped cleanly inside boxW - 16)
      const maxTextW = boxW - 16;
      this.ctx.font = '500 12px "Host Grotesk", system-ui, sans-serif';
      this.ctx.fillStyle = isDragging
        ? this.colors.accent
        : (isActive ? this.colors.ink : this.colors.ink);
      this.ctx.textAlign = 'center';
      this.ctx.textBaseline = 'middle';
      this.ctx.fillText(this.truncateText(displayTitle, maxTextW), bx, by - 8);

      // Subtitle (mono coordinates or department)
      this.ctx.font = '400 10px "Atkinson Hyperlegible Mono", monospace';
      this.ctx.fillStyle = isActive ? this.colors.cool : this.colors.muted;
      this.ctx.fillText(this.truncateText(displaySub, maxTextW), bx, by + 10);

      // Tour Step Index Marker
      if (this.state.is_route_active && this.state.route_queue) {
        this.drawBayTourBadge(name, bx, by - halfH - 10);
      }

      this.ctx.restore();
    }
  }

  drawBayTourBadge(name, x, y) {
    const queue = this.state.route_queue;
    const curIdx = this.state.route_index || 0;
    const indices = [];
    queue.forEach((qName, i) => {
      if (qName === name) indices.push(i);
    });
    if (indices.length === 0) return;

    const isCurrent = queue[curIdx] === name;
    const hasCompleted = indices.some((i) => i < curIdx);
    const nextUpcoming = indices.find((i) => i > curIdx);

    this.ctx.save();
    this.ctx.beginPath();
    this.ctx.roundRect(x - 10, y - 9, 20, 18, 4);

    let text = String((nextUpcoming !== undefined ? nextUpcoming : indices[0]) + 1);
    if (isCurrent) {
      this.ctx.fillStyle = this.colors.cool;
      this.ctx.fill();
      this.ctx.fillStyle = this.colors.darkInk;
      text = String(curIdx + 1);
    } else if (hasCompleted && nextUpcoming === undefined) {
      this.ctx.fillStyle = this.colors.ok;
      this.ctx.fill();
      this.ctx.fillStyle = this.colors.darkInk;
      text = '✓';
    } else if (hasCompleted) {
      this.ctx.fillStyle = this.colors.ok;
      this.ctx.strokeStyle = this.colors.cool;
      this.ctx.lineWidth = 1.5;
      this.ctx.fill();
      this.ctx.stroke();
      this.ctx.fillStyle = this.colors.darkInk;
      text = String(nextUpcoming + 1);
    } else {
      this.ctx.fillStyle = this.colors.pillBg;
      this.ctx.strokeStyle = this.colors.ruleStrong;
      this.ctx.lineWidth = 1;
      this.ctx.fill();
      this.ctx.stroke();
      this.ctx.fillStyle = this.colors.muted;
    }

    this.ctx.font = '500 10px "Atkinson Hyperlegible Mono", monospace';
    this.ctx.textAlign = 'center';
    this.ctx.textBaseline = 'middle';
    this.ctx.fillText(text, x, y + 0.5);
    this.ctx.restore();
  }

  drawObstacles() {
    if (!Array.isArray(this.state.obstacles) || this.state.obstacles.length === 0) return;

    this.ctx.save();
    for (const obs of this.state.obstacles) {
      if (!obs || typeof obs.x !== 'number' || typeof obs.y !== 'number') continue;
      const ox = obs.x;
      const oy = obs.y;
      const r = obs.radius || 52;
      const pulse = this.prefersReducedMotion ? 0 : Math.sin(this.pulsePhase * 2.2) * 3;

      // Soft translucent hazard footprint
      this.ctx.beginPath();
      this.ctx.arc(ox, oy, r, 0, Math.PI * 2);
      this.ctx.fillStyle = 'rgba(229, 111, 93, 0.16)';
      this.ctx.fill();

      // Dashed outer avoidance boundary
      this.ctx.beginPath();
      this.ctx.setLineDash([6, 4]);
      this.ctx.arc(ox, oy, r + 6 + pulse, 0, Math.PI * 2);
      this.ctx.strokeStyle = this.colors.bad;
      this.ctx.lineWidth = 1.5;
      this.ctx.stroke();
      this.ctx.setLineDash([]);

      // Inner X hazard center mark
      this.ctx.beginPath();
      this.ctx.moveTo(ox - 7, oy - 7);
      this.ctx.lineTo(ox + 7, oy + 7);
      this.ctx.moveTo(ox + 7, oy - 7);
      this.ctx.lineTo(ox - 7, oy + 7);
      this.ctx.strokeStyle = this.colors.bad;
      this.ctx.lineWidth = 2;
      this.ctx.stroke();

      const tag = obs.source === 'manual' ? 'OBS · MAP' : 'OBS · SONAR';
      const labelY = oy < 44 ? oy + r + 16 : oy - r - 14;
      this.drawTagPill(tag, ox, labelY, this.colors.bad, this.colors.badSoft);
    }
    this.ctx.restore();
  }

  drawCustomWaypoint() {
    if (!this.state.custom_waypoint) return;
    const [wx, wy] = this.state.custom_waypoint;

    this.ctx.save();
    const radius = this.prefersReducedMotion ? 16 : 15 + Math.sin(this.pulsePhase * 2) * 3;

    this.ctx.beginPath();
    this.ctx.arc(wx, wy, radius + 7, 0, Math.PI * 2);
    this.ctx.strokeStyle = this.colors.coolSoft;
    this.ctx.lineWidth = 1;
    this.ctx.stroke();

    this.ctx.beginPath();
    this.ctx.arc(wx, wy, radius, 0, Math.PI * 2);
    this.ctx.strokeStyle = this.colors.cool;
    this.ctx.lineWidth = 1.5;
    this.ctx.stroke();

    // Precision crosshair
    this.ctx.beginPath();
    this.ctx.moveTo(wx - 7, wy);
    this.ctx.lineTo(wx + 7, wy);
    this.ctx.moveTo(wx, wy - 7);
    this.ctx.lineTo(wx, wy + 7);
    this.ctx.stroke();

    const labelY = wy < 46 ? wy + 34 : wy - 28;
    this.drawTagPill(`Waypoint ${wx}, ${wy}`, wx, labelY, this.colors.cool, this.colors.coolSoft);
    this.ctx.restore();
  }

  drawRover() {
    if (!this.state.rover_screen_pos) return;
    const [rx, ry] = this.state.rover_screen_pos;
    const angle = this.state.rover_screen_angle || 0;
    const rad = (angle * Math.PI) / 180;

    const hwState = this.state.hardware_telemetry && this.state.hardware_telemetry.connected
      ? this.state.hardware_telemetry.state
      : 'STANDBY';
    const isHalted = hwState === 'OBSTACLE_HALT';
    const isRadar = typeof hwState === 'string' && hwState.startsWith('RADAR_');

    const roverStroke = isHalted ? this.colors.bad : (isRadar ? this.colors.accent : this.colors.ok);
    const roverFill = isHalted ? this.colors.badSoft : (isRadar ? this.colors.accentSoft : this.colors.okSoft);

    this.ctx.save();
    this.ctx.translate(rx, ry);

    // Outer Safety Clearance Ring
    this.ctx.beginPath();
    this.ctx.arc(0, 0, 27, 0, Math.PI * 2);
    this.ctx.strokeStyle = roverFill;
    this.ctx.lineWidth = 1.5;
    this.ctx.stroke();

    // Oriented Chassis Box
    this.ctx.rotate(rad);
    this.ctx.strokeStyle = roverStroke;
    this.ctx.fillStyle = roverFill;
    this.ctx.lineWidth = 2;
    this.ctx.beginPath();
    this.ctx.roundRect(-15, -15, 30, 30, 5);
    this.ctx.fill();
    this.ctx.stroke();

    // Heading Pointer Triangle
    this.ctx.beginPath();
    this.ctx.moveTo(0, -5.5);
    this.ctx.lineTo(22, 0);
    this.ctx.lineTo(0, 5.5);
    this.ctx.closePath();
    this.ctx.fillStyle = roverStroke;
    this.ctx.fill();

    this.ctx.restore();

    const labelY = ry < 50 ? ry + 38 : ry - 36;
    this.drawTagPill(`Rover 42  ${Math.round(angle)}°`, rx, labelY, roverStroke, roverFill);
  }

  drawDwellRing(x, y, remaining, total) {
    const safeTotal = total || 5.0;
    const progress = Math.max(0, Math.min(1, remaining / safeTotal));
    const radius = 48;

    this.ctx.save();
    this.ctx.beginPath();
    this.ctx.arc(x, y, radius, 0, Math.PI * 2);
    this.ctx.strokeStyle = this.colors.accentSoft;
    this.ctx.lineWidth = 3;
    this.ctx.stroke();

    this.ctx.beginPath();
    const startAngle = -Math.PI / 2;
    this.ctx.arc(x, y, radius, startAngle, startAngle + Math.PI * 2 * progress);
    this.ctx.strokeStyle = this.colors.accent;
    this.ctx.lineWidth = 3;
    this.ctx.lineCap = 'round';
    this.ctx.stroke();

    const labelY = y + radius + 16 > this.height - 14 ? y - radius - 16 : y + radius + 16;
    this.drawTagPill(`Dwell ${remaining.toFixed(1)} s`, x, labelY, this.colors.accent, this.colors.accentSoft);
    this.ctx.restore();
  }

  drawActiveVector() {
    if (!this.state.rover_screen_pos) return;
    const [rx, ry] = this.state.rover_screen_pos;

    let targetX;
    let targetY;
    if (this.state.custom_waypoint) {
      [targetX, targetY] = this.state.custom_waypoint;
    } else if (
      this.state.has_target &&
      this.state.active_station &&
      this.state.bays &&
      this.state.bays[this.state.active_station]
    ) {
      const activePos = this.getBayPos(this.state.active_station);
      if (activePos) {
        [targetX, targetY] = activePos;
      }
    }

    if (targetX === undefined || targetY === undefined) return;

    const isDwelling = (
      this.state.docking_phase === 'DWELLING' &&
      this.state.dwell_remaining !== undefined &&
      this.state.dwell_remaining > 0
    );

    if (isDwelling) {
      this.drawDwellRing(targetX, targetY, this.state.dwell_remaining, this.state.dwell_total);
    }

    const detour = Array.isArray(this.state.detour_coords) && this.state.detour_coords.length === 2
      ? this.state.detour_coords
      : null;

    this.ctx.save();
    if (detour && !isDwelling) {
      const [dx, dy] = detour;

      // 1. Active Bypass Leg (Rover -> Detour Waypoint in amber)
      this.ctx.setLineDash([7, 5]);
      this.ctx.lineDashOffset = this.prefersReducedMotion ? 0 : -this.pulsePhase * 7;
      this.ctx.strokeStyle = this.colors.accent;
      this.ctx.lineWidth = 2;
      this.ctx.beginPath();
      this.ctx.moveTo(rx, ry);
      this.ctx.lineTo(dx, dy);
      this.ctx.stroke();

      // 2. Continuation Leg (Detour Waypoint -> Final Station)
      this.ctx.setLineDash([4, 6]);
      this.ctx.strokeStyle = this.colors.coolSoft;
      this.ctx.lineWidth = 1.5;
      this.ctx.beginPath();
      this.ctx.moveTo(dx, dy);
      this.ctx.lineTo(targetX, targetY);
      this.ctx.stroke();

      // 3. Bypass Node Ring & Label
      this.ctx.setLineDash([]);
      this.ctx.beginPath();
      this.ctx.arc(dx, dy, 11, 0, Math.PI * 2);
      this.ctx.fillStyle = this.colors.accentSoft;
      this.ctx.fill();
      this.ctx.strokeStyle = this.colors.accent;
      this.ctx.lineWidth = 1.75;
      this.ctx.stroke();

      const detLabelY = dy < 40 ? dy + 24 : dy - 22;
      this.drawTagPill('Bypass', dx, detLabelY, this.colors.accent, this.colors.accentSoft);
    } else {
      this.ctx.setLineDash([7, 5]);
      this.ctx.lineDashOffset = this.prefersReducedMotion ? 0 : -this.pulsePhase * 7;
      this.ctx.strokeStyle = isDwelling ? this.colors.accent : this.colors.cool;
      this.ctx.lineWidth = 1.75;

      this.ctx.beginPath();
      this.ctx.moveTo(rx, ry);
      this.ctx.lineTo(targetX, targetY);
      this.ctx.stroke();

      const midX = (rx + targetX) / 2;
      const midY = (ry + targetY) / 2;
      const distPx = Math.round(Math.hypot(targetX - rx, targetY - ry));
      this.ctx.setLineDash([]);
      this.drawTagPill(
        `${distPx} px`,
        midX,
        midY,
        isDwelling ? this.colors.accent : this.colors.cool,
        isDwelling ? this.colors.accentSoft : this.colors.coolSoft
      );
    }
    this.ctx.restore();
  }

  drawTagPill(text, cx, cy, textColor, borderColor) {
    this.ctx.save();
    this.ctx.font = '500 10px "Atkinson Hyperlegible Mono", monospace';
    const textW = this.ctx.measureText(text).width;
    const w = Math.ceil(textW) + 14;
    const h = 20;
    const clampedX = Math.max(w / 2 + 4, Math.min(this.width - w / 2 - 4, cx));
    const clampedY = Math.max(h / 2 + 4, Math.min(this.height - h / 2 - 4, cy));

    this.ctx.fillStyle = this.colors.pillBg;
    this.ctx.strokeStyle = borderColor || this.colors.rule;
    this.ctx.lineWidth = 1;
    this.ctx.beginPath();
    this.ctx.roundRect(clampedX - w / 2, clampedY - h / 2, w, h, 4);
    this.ctx.fill();
    this.ctx.stroke();

    this.ctx.fillStyle = textColor || this.colors.ink;
    this.ctx.textAlign = 'center';
    this.ctx.textBaseline = 'middle';
    this.ctx.fillText(text, clampedX, clampedY + 0.5);
    this.ctx.restore();
  }
}

window.ArenaCanvas = ArenaCanvas;
