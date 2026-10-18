/**
 * ==============================================================================
 * CYBER-AMR ARENA CANVAS CONTROLLER
 * High-performance HTML5 Optical HUD & Interactive Arena Canvas
 * Features:
 *   - Ground Anchor ID:0 coordinate frame rendering
 *   - Rover ID:42 reticle, heading vector & trail
 *   - Bulletproof drag-and-drop bay repositioning with optimistic client locks
 *   - One-click floor waypoint placement
 *   - Animated mission trajectory & laser vector path
 * ==============================================================================
 */

class ArenaCanvas {
  constructor(canvasId) {
    this.canvas = document.getElementById(canvasId);
    this.ctx = this.canvas.getContext('2d');
    
    // Internal resolution is fixed to match video stream 960x640
    this.width = 960;
    this.height = 640;
    
    // State cache from WebSocket
    this.state = null;
    
    // Robust Drag and Drop State
    this.draggingBay = null;
    this.dragCurrentPos = null;
    this.dragOffset = { x: 0, y: 0 };
    this.hoveredBay = null;

    // Optimistic locks to prevent high-frequency telemetry from reverting drops
    this.optimisticPositions = {};
    this.optimisticTimers = {};
    
    // Animation tick
    this.pulsePhase = 0;
    
    this.initEvents();
    this.startAnimationLoop();
  }

  updateState(newState) {
    const now = Date.now();

    // 1. Maintain active optimistic locks on bays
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

      // 2. Never let server overwrite the bay currently being dragged
      if (this.draggingBay && this.dragCurrentPos && newState.bays[this.draggingBay]) {
        newState.bays[this.draggingBay].screen_pos = [...this.dragCurrentPos];
      }
    }

    this.state = newState;
  }

  // Convert client mouse event coordinates to exact 960x640 canvas coordinate space
  getCanvasCoords(e) {
    const rect = this.canvas.getBoundingClientRect();
    const scaleX = this.width / rect.width;
    const scaleY = this.height / rect.height;
    return {
      x: Math.round((e.clientX - rect.left) * scaleX),
      y: Math.round((e.clientY - rect.top) * scaleY)
    };
  }

  initEvents() {
    // Mouse down starts on the canvas
    this.canvas.addEventListener('mousedown', (e) => this.handleMouseDown(e));

    // Mouse move and mouse up are bound to window so fast drags outside canvas never freeze or drop
    window.addEventListener('mousemove', (e) => this.handleMouseMove(e));
    window.addEventListener('mouseup', (e) => this.handleMouseUp(e));
  }

  getBayAt(x, y) {
    if (!this.state || !this.state.bays) return null;
    const boxSize = 80;
    const half = boxSize / 2;

    for (const [name, bay] of Object.entries(this.state.bays)) {
      let bx = bay.screen_pos[0];
      let by = bay.screen_pos[1];

      // Prioritize active drag or optimistic positions
      if (this.draggingBay === name && this.dragCurrentPos) {
        bx = this.dragCurrentPos[0];
        by = this.dragCurrentPos[1];
      } else if (this.optimisticPositions[name]) {
        bx = this.optimisticPositions[name][0];
        by = this.optimisticPositions[name][1];
      }

      if (x >= bx - half && x <= bx + half && y >= by - half && y <= by + half) {
        return { name, bay, bx, by };
      }
    }
    return null;
  }

  handleMouseDown(e) {
    if (e.button !== 0) return; // Left click only
    const { x, y } = this.getCanvasCoords(e);
    
    // Bounds check to avoid capturing clicks outside canvas area
    if (x < 0 || x > this.width || y < 0 || y > this.height) return;

    const hit = this.getBayAt(x, y);
    if (hit) {
      // Start dragging this bay with its current position
      this.draggingBay = hit.name;
      this.dragCurrentPos = [hit.bx, hit.by];
      this.dragOffset = { x: x - hit.bx, y: y - hit.by };
      this.canvas.style.cursor = 'grabbing';
      
      // Select this station on backend
      fetch(`/api/select_station?name=${encodeURIComponent(hit.name)}`, { method: 'POST' })
        .catch(err => console.error("Error selecting station:", err));
    } else {
      // Clicked on empty warehouse floor -> Set custom waypoint!
      this.setCustomWaypoint(x, y);
    }
  }

  handleMouseMove(e) {
    const { x, y } = this.getCanvasCoords(e);

    // If currently dragging, update position smoothly and reliably
    if (this.draggingBay) {
      const newX = Math.round(x - this.dragOffset.x);
      const newY = Math.round(y - this.dragOffset.y);

      // Clamp inside arena borders with 45px safety margin
      this.dragCurrentPos = [
        Math.max(45, Math.min(this.width - 45, newX)),
        Math.max(45, Math.min(this.height - 45, newY))
      ];

      // Keep local state in sync immediately
      if (this.state && this.state.bays && this.state.bays[this.draggingBay]) {
        this.state.bays[this.draggingBay].screen_pos = [...this.dragCurrentPos];
      }

      this.canvas.style.cursor = 'grabbing';
      return;
    }

    // Hover check (only within canvas)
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

  handleMouseUp(e) {
    if (this.draggingBay && this.dragCurrentPos) {
      const bayName = this.draggingBay;
      const finalPos = [this.dragCurrentPos[0], this.dragCurrentPos[1]];

      // Set optimistic lock for 1500ms so incoming WebSocket frames cannot revert the drop
      this.optimisticPositions[bayName] = finalPos;
      this.optimisticTimers[bayName] = Date.now() + 1500;

      // Update local state immediately
      if (this.state && this.state.bays && this.state.bays[bayName]) {
        this.state.bays[bayName].screen_pos = [...finalPos];
      }

      this.draggingBay = null;
      this.dragCurrentPos = null;
      this.canvas.style.cursor = 'crosshair';

      // Persist to backend
      fetch('/api/update_bay_pos', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          name: bayName,
          screen_x: finalPos[0],
          screen_y: finalPos[1]
        })
      })
      .then(res => res.json())
      .then(data => {
        console.log(`[WMS] Station "${bayName}" successfully updated to:`, finalPos);
      })
      .catch(err => console.error("Error updating bay position:", err));
    }
  }

  setCustomWaypoint(x, y) {
    fetch('/api/custom_waypoint', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ screen_x: x, screen_y: y })
    }).catch(err => console.error("Error setting custom waypoint:", err));
  }

  startAnimationLoop() {
    const render = () => {
      this.pulsePhase = (this.pulsePhase + 0.05) % (Math.PI * 2);
      this.draw();
      requestAnimationFrame(render);
    };
    requestAnimationFrame(render);
  }

  draw() {
    this.ctx.clearRect(0, 0, this.width, this.height);
    if (!this.state) return;

    // 1. Draw Ground Anchor Coordinate Axes (if visible)
    this.drawGroundAnchor();

    // 2. Draw Predefined Warehouse Bays
    this.drawBays();

    // 3. Draw Custom Waypoint (if active)
    this.drawCustomWaypoint();

    // 4. Draw Rover Reticle & Heading
    this.drawRover();

    // 5. Draw Dynamic Vector Navigation Trajectory
    this.drawTrajectory();
  }

  drawGroundAnchor() {
    if (!this.state.anchor_screen_pos) return;
    const [ax, ay] = this.state.anchor_screen_pos;
    const angle = this.state.anchor_screen_angle || 0;
    const rad = (angle * Math.PI) / 180;

    this.ctx.save();
    this.ctx.translate(ax, ay);
    this.ctx.rotate(rad);

    // Coordinate Frame Crosshairs
    const axisLen = 45;
    
    // X Axis (Red)
    this.ctx.beginPath();
    this.ctx.moveTo(0, 0);
    this.ctx.lineTo(axisLen, 0);
    this.ctx.strokeStyle = '#EF4444';
    this.ctx.lineWidth = 2.5;
    this.ctx.stroke();

    // Y Axis (Green)
    this.ctx.beginPath();
    this.ctx.moveTo(0, 0);
    this.ctx.lineTo(0, axisLen);
    this.ctx.strokeStyle = '#10B981';
    this.ctx.lineWidth = 2.5;
    this.ctx.stroke();

    // Origin Center Circle
    this.ctx.beginPath();
    this.ctx.arc(0, 0, 4, 0, Math.PI * 2);
    this.ctx.fillStyle = '#00F0FF';
    this.ctx.fill();

    this.ctx.restore();

    // Text Label above Anchor
    this.ctx.font = '600 10px "JetBrains Mono"';
    this.ctx.fillStyle = '#00F0FF';
    this.ctx.textAlign = 'center';
    this.ctx.fillText('ANCHOR-0 (WORLD ORIGIN)', ax, ay - 14);
  }

  drawBays() {
    if (!this.state.bays) return;
    const boxSize = 80;
    const half = boxSize / 2;

    for (const [name, bay] of Object.entries(this.state.bays)) {
      // Determine effective coordinate: dragged > optimistic > server
      let bx = bay.screen_pos[0];
      let by = bay.screen_pos[1];

      if (this.draggingBay === name && this.dragCurrentPos) {
        bx = this.dragCurrentPos[0];
        by = this.dragCurrentPos[1];
      } else if (this.optimisticPositions[name]) {
        bx = this.optimisticPositions[name][0];
        by = this.optimisticPositions[name][1];
      }

      const isActive = (this.state.active_station === name && !this.state.custom_waypoint && this.state.has_target);
      const isHovered = (this.hoveredBay === name);
      const isDragging = (this.draggingBay === name);

      this.ctx.save();

      // Background Box Styling
      if (isActive) {
        this.ctx.fillStyle = 'rgba(0, 240, 255, 0.18)';
        this.ctx.strokeStyle = '#00F0FF';
        this.ctx.lineWidth = 2;
      } else if (isDragging) {
        this.ctx.fillStyle = 'rgba(245, 158, 11, 0.28)';
        this.ctx.strokeStyle = '#F59E0B';
        this.ctx.lineWidth = 2.5;
      } else if (isHovered) {
        this.ctx.fillStyle = 'rgba(255, 255, 255, 0.12)';
        this.ctx.strokeStyle = '#38BDF8';
        this.ctx.lineWidth = 1.5;
      } else {
        this.ctx.fillStyle = 'rgba(16, 23, 38, 0.55)';
        this.ctx.strokeStyle = 'rgba(255, 255, 255, 0.25)';
        this.ctx.lineWidth = 1;
      }

      this.ctx.fillRect(bx - half, by - half, boxSize, boxSize);
      this.ctx.strokeRect(bx - half, by - half, boxSize, boxSize);

      // Sci-fi Corner Reticles
      const corner = 8;
      this.ctx.strokeStyle = isActive ? '#00F0FF' : (isDragging ? '#F59E0B' : '#94A3B8');
      this.ctx.lineWidth = 2;
      
      // Top-Left
      this.ctx.beginPath();
      this.ctx.moveTo(bx - half, by - half + corner);
      this.ctx.lineTo(bx - half, by - half);
      this.ctx.lineTo(bx - half + corner, by - half);
      this.ctx.stroke();

      // Top-Right
      this.ctx.beginPath();
      this.ctx.moveTo(bx + half - corner, by - half);
      this.ctx.lineTo(bx + half, by - half);
      this.ctx.lineTo(bx + half, by - half + corner);
      this.ctx.stroke();

      // Bottom-Right
      this.ctx.beginPath();
      this.ctx.moveTo(bx + half, by + half - corner);
      this.ctx.lineTo(bx + half, by + half);
      this.ctx.lineTo(bx + half - corner, by + half);
      this.ctx.stroke();

      // Bottom-Left
      this.ctx.beginPath();
      this.ctx.moveTo(bx - half + corner, by + half);
      this.ctx.lineTo(bx - half, by + half);
      this.ctx.lineTo(bx - half, by + half - corner);
      this.ctx.stroke();

      // Bay Label
      this.ctx.font = '700 11px "Outfit", sans-serif';
      this.ctx.fillStyle = isActive ? '#00F0FF' : (isDragging ? '#FBBF24' : '#FFFFFF');
      this.ctx.textAlign = 'center';
      this.ctx.fillText(name.toUpperCase(), bx, by - 6);

      // Category / Coordinate Subtitle
      this.ctx.font = '600 9px "JetBrains Mono", monospace';
      this.ctx.fillStyle = isActive ? '#38BDF8' : '#94A3B8';
      this.ctx.fillText(bay.label || `(${bx}, ${by})`, bx, by + 12);

      // Active Target Badge / Multi-Stop Route Badge
      if (this.state.is_route_active && this.state.route_queue) {
        const queue = this.state.route_queue;
        const curIdx = this.state.route_index || 0;
        const indices = [];
        queue.forEach((qName, i) => { if (qName === name) indices.push(i); });

        if (indices.length > 0) {
          const isCurrent = (queue[curIdx] === name);
          const hasCompletedVisit = indices.some(i => i < curIdx);
          const hasUpcomingVisit = indices.some(i => i > curIdx);

          this.ctx.save();
          this.ctx.beginPath();
          this.ctx.arc(bx, by - half - 9, 8, 0, Math.PI * 2);
          if (isCurrent) {
            this.ctx.fillStyle = '#00F0FF';
            this.ctx.fill();
            this.ctx.font = '700 9px "JetBrains Mono"';
            this.ctx.fillStyle = '#080A0F';
            this.ctx.textAlign = 'center';
            this.ctx.textBaseline = 'middle';
            this.ctx.fillText(String(curIdx + 1), bx, by - half - 9);
          } else if (hasCompletedVisit && !hasUpcomingVisit) {
            this.ctx.fillStyle = '#10B981';
            this.ctx.fill();
            this.ctx.font = '700 9px "JetBrains Mono"';
            this.ctx.fillStyle = '#080A0F';
            this.ctx.textAlign = 'center';
            this.ctx.textBaseline = 'middle';
            this.ctx.fillText('✓', bx, by - half - 9);
          } else if (hasCompletedVisit && hasUpcomingVisit) {
            this.ctx.fillStyle = '#10B981';
            this.ctx.strokeStyle = '#00F0FF';
            this.ctx.lineWidth = 1.5;
            this.ctx.fill();
            this.ctx.stroke();
            this.ctx.font = '700 8px "JetBrains Mono"';
            this.ctx.fillStyle = '#080A0F';
            this.ctx.textAlign = 'center';
            this.ctx.textBaseline = 'middle';
            this.ctx.fillText('✓', bx, by - half - 9);
          } else {
            const nextIdx = indices.find(i => i > curIdx);
            this.ctx.fillStyle = 'rgba(16, 23, 38, 0.9)';
            this.ctx.strokeStyle = 'rgba(255, 255, 255, 0.3)';
            this.ctx.lineWidth = 1;
            this.ctx.fill();
            this.ctx.stroke();
            this.ctx.font = '600 8px "JetBrains Mono"';
            this.ctx.fillStyle = '#94A3B8';
            this.ctx.textAlign = 'center';
            this.ctx.textBaseline = 'middle';
            this.ctx.fillText(String((nextIdx !== undefined ? nextIdx : indices[0]) + 1), bx, by - half - 9);
          }
          this.ctx.restore();
        }
      } else if (isActive) {
        this.ctx.fillStyle = '#00F0FF';
        this.ctx.beginPath();
        this.ctx.arc(bx, by - half - 6, 3, 0, Math.PI * 2);
        this.ctx.fill();
      }

      this.ctx.restore();
    }
  }

  drawCustomWaypoint() {
    if (!this.state.custom_waypoint) return;
    const [wx, wy] = this.state.custom_waypoint;

    this.ctx.save();

    // Dynamic Pulsing Rings
    const pulseRadius = 14 + Math.sin(this.pulsePhase * 2) * 5;
    
    this.ctx.beginPath();
    this.ctx.arc(wx, wy, pulseRadius + 8, 0, Math.PI * 2);
    this.ctx.strokeStyle = 'rgba(0, 240, 255, 0.35)';
    this.ctx.lineWidth = 1.5;
    this.ctx.stroke();

    this.ctx.beginPath();
    this.ctx.arc(wx, wy, pulseRadius, 0, Math.PI * 2);
    this.ctx.strokeStyle = '#00F0FF';
    this.ctx.lineWidth = 2;
    this.ctx.stroke();

    // Center Crosshair
    this.ctx.strokeStyle = '#00F0FF';
    this.ctx.lineWidth = 1.5;
    this.ctx.beginPath();
    this.ctx.moveTo(wx - 8, wy);
    this.ctx.lineTo(wx + 8, wy);
    this.ctx.moveTo(wx, wy - 8);
    this.ctx.lineTo(wx, wy + 8);
    this.ctx.stroke();

    // Label
    this.ctx.font = '700 10px "JetBrains Mono", monospace';
    this.ctx.fillStyle = '#00F0FF';
    this.ctx.textAlign = 'center';
    this.ctx.fillText(`TARGET: (${wx}, ${wy})`, wx, wy - 26);

    this.ctx.restore();
  }

  drawRover() {
    if (!this.state.rover_screen_pos) return;
    const [rx, ry] = this.state.rover_screen_pos;
    const angle = this.state.rover_screen_angle || 0;
    const rad = (angle * Math.PI) / 180;

    this.ctx.save();
    this.ctx.translate(rx, ry);

    // Rover Body Outer Radar Halo
    this.ctx.beginPath();
    this.ctx.arc(0, 0, 28, 0, Math.PI * 2);
    this.ctx.strokeStyle = 'rgba(16, 185, 129, 0.4)';
    this.ctx.lineWidth = 1.5;
    this.ctx.stroke();

    // Rotating Orientation Vector
    this.ctx.rotate(rad);

    // Vehicle Chassis Outline
    this.ctx.strokeStyle = '#10B981';
    this.ctx.fillStyle = 'rgba(16, 185, 129, 0.2)';
    this.ctx.lineWidth = 2.5;
    this.ctx.beginPath();
    this.ctx.roundRect(-16, -16, 32, 32, 6);
    this.ctx.fill();
    this.ctx.stroke();

    // Direction Nose Arrow (Pointing Forward in Rover Heading)
    this.ctx.beginPath();
    this.ctx.moveTo(0, -6);
    this.ctx.lineTo(24, 0);
    this.ctx.lineTo(0, 6);
    this.ctx.closePath();
    this.ctx.fillStyle = '#34D399';
    this.ctx.fill();

    this.ctx.restore();

    // HUD Label above Rover
    this.ctx.font = '700 10px "JetBrains Mono"';
    this.ctx.fillStyle = '#34D399';
    this.ctx.textAlign = 'center';
    this.ctx.fillText(`ROVER-42 [${Math.round(angle)}°]`, rx, ry - 34);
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

  drawDwellRing(x, y, remaining, total) {
    total = total || 5.0;
    const progress = Math.max(0, Math.min(1, remaining / total));
    const radius = 50;

    this.ctx.save();

    // Background track ring
    this.ctx.beginPath();
    this.ctx.arc(x, y, radius, 0, Math.PI * 2);
    this.ctx.strokeStyle = 'rgba(245, 158, 11, 0.25)';
    this.ctx.lineWidth = 4;
    this.ctx.stroke();

    // Progress countdown arc
    this.ctx.beginPath();
    const startAngle = -Math.PI / 2;
    const endAngle = startAngle + (Math.PI * 2 * progress);
    this.ctx.arc(x, y, radius, startAngle, endAngle);
    this.ctx.strokeStyle = '#F59E0B';
    this.ctx.lineWidth = 4;
    this.ctx.lineCap = 'round';
    this.ctx.shadowColor = '#F59E0B';
    this.ctx.shadowBlur = 10;
    this.ctx.stroke();

    // Dwell text pill
    this.ctx.shadowBlur = 0;
    this.ctx.fillStyle = 'rgba(8, 10, 15, 0.9)';
    this.ctx.strokeStyle = 'rgba(245, 158, 11, 0.6)';
    this.ctx.lineWidth = 1;
    this.ctx.fillRect(x - 44, y + radius + 4, 88, 18);
    this.ctx.strokeRect(x - 44, y + radius + 4, 88, 18);

    this.ctx.font = '700 9px "JetBrains Mono"';
    this.ctx.fillStyle = '#FBBF24';
    this.ctx.textAlign = 'center';
    this.ctx.textBaseline = 'middle';
    this.ctx.fillText(`DWELL: ${remaining.toFixed(1)}s`, x, y + radius + 13);

    this.ctx.restore();
  }

  drawTrajectory() {
    if (!this.state.rover_screen_pos) return;
    const [rx, ry] = this.state.rover_screen_pos;

    // 1. If multi-stop warehouse tour is active, render full interconnected mission route
    if (this.state.is_route_active && this.state.route_queue && this.state.route_queue.length > 0) {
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

        if (i < curIdx) {
          // Completed route leg
          this.ctx.strokeStyle = 'rgba(16, 185, 129, 0.4)';
          this.ctx.setLineDash([4, 4]);
          this.ctx.lineWidth = 1.5;
        } else if (i === curIdx) {
          // Active leg between stations
          this.ctx.strokeStyle = 'rgba(0, 240, 255, 0.4)';
          this.ctx.setLineDash([6, 6]);
          this.ctx.lineWidth = 2;
        } else {
          // Future pending leg
          this.ctx.strokeStyle = 'rgba(255, 255, 255, 0.12)';
          this.ctx.setLineDash([4, 6]);
          this.ctx.lineWidth = 1;
        }
        this.ctx.stroke();
      }
      this.ctx.restore();
    }

    // 2. Active target coordinates (Station or Custom Waypoint)
    let targetX, targetY;
    if (this.state.custom_waypoint) {
      [targetX, targetY] = this.state.custom_waypoint;
    } else if (this.state.has_target && this.state.active_station && this.state.bays && this.state.bays[this.state.active_station]) {
      const activePos = this.getBayPos(this.state.active_station);
      if (activePos) {
        [targetX, targetY] = activePos;
      }
    }

    if (targetX === undefined || targetY === undefined) return;

    // 3. If in DWELLING phase at active station, draw circular animated progress ring!
    if (this.state.docking_phase === 'DWELLING' && this.state.dwell_remaining !== undefined && this.state.dwell_remaining > 0) {
      this.drawDwellRing(targetX, targetY, this.state.dwell_remaining, this.state.dwell_total);
    }

    // 4. Draw Laser Vector Path from Rover to current target
    this.ctx.save();
    this.ctx.setLineDash([8, 6]);
    this.ctx.lineDashOffset = -this.pulsePhase * 8;
    this.ctx.strokeStyle = this.state.docking_phase === 'DWELLING' ? '#F59E0B' : '#38BDF8';
    this.ctx.lineWidth = 2;

    this.ctx.beginPath();
    this.ctx.moveTo(rx, ry);
    this.ctx.lineTo(targetX, targetY);
    this.ctx.stroke();

    // Distance & Alignment Vector Annotation
    const midX = (rx + targetX) / 2;
    const midY = (ry + targetY) / 2;
    const distPx = Math.hypot(targetX - rx, targetY - ry);

    this.ctx.setLineDash([]);
    this.ctx.fillStyle = 'rgba(8, 10, 15, 0.85)';
    this.ctx.strokeStyle = this.state.docking_phase === 'DWELLING' ? 'rgba(245, 158, 11, 0.6)' : 'rgba(0, 240, 255, 0.4)';
    this.ctx.lineWidth = 1;
    this.ctx.fillRect(midX - 35, midY - 12, 70, 22);
    this.ctx.strokeRect(midX - 35, midY - 12, 70, 22);

    this.ctx.font = '600 10px "JetBrains Mono"';
    this.ctx.fillStyle = this.state.docking_phase === 'DWELLING' ? '#FBBF24' : '#00F0FF';
    this.ctx.textAlign = 'center';
    this.ctx.textBaseline = 'middle';
    this.ctx.fillText(`${Math.round(distPx)} px`, midX, midY);

    this.ctx.restore();
  }
}

window.ArenaCanvas = ArenaCanvas;
