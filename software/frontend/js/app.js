/**
 * ==============================================================================
 * CYBER-AMR WMS SUPERVISORY STATION - MAIN CLIENT APPLICATION
 * High-frequency WebSocket Client, State Synchronization & DOM Hydration
 * ==============================================================================
 */

document.addEventListener('DOMContentLoaded', () => {
  // 1. Initialize Subsystems
  const arenaCanvas = new ArenaCanvas('arena-canvas');
  const controls = new ControlsManager();

  // 2. Local State Cache
  let lastBaysJson = '';
  let ws = null;
  let reconnectInterval = 1000;

  // 3. Digital Clock Routine
  const clockEl = document.getElementById('clock-display');
  function updateClock() {
    if (clockEl) {
      const now = new Date();
      clockEl.textContent = now.toTimeString().split(' ')[0];
    }
  }
  setInterval(updateClock, 1000);
  updateClock();

  // 4. WebSocket Client Connection Loop
  function connectWebSocket() {
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const wsUrl = `${protocol}//${window.location.host}/ws/telemetry`;
    
    ws = new WebSocket(wsUrl);

    ws.onopen = () => {
      console.log("[Cyber-AMR WS] Telemetry stream connected.");
      reconnectInterval = 1000;
      updateLinkPill(true);
    };

    ws.onmessage = (event) => {
      try {
        const data = JSON.parse(event.data);
        arenaCanvas.updateState(data);
        hydrateDashboard(data);
      } catch (err) {
        console.error("[Cyber-AMR WS] Message parsing error:", err);
      }
    };

    ws.onerror = (err) => {
      console.warn("[Cyber-AMR WS] Stream error:", err);
      updateLinkPill(false);
    };

    ws.onclose = () => {
      console.warn(`[Cyber-AMR WS] Disconnected. Reconnecting in ${reconnectInterval}ms...`);
      updateLinkPill(false);
      setTimeout(connectWebSocket, reconnectInterval);
      reconnectInterval = Math.min(reconnectInterval * 1.5, 5000);
    };
  }

  // 5. Update Status Pills in Header
  function updateLinkPill(isConnected) {
    const pill = document.getElementById('pill-link');
    const txt = document.getElementById('txt-link');
    if (!pill || !txt) return;

    if (isConnected) {
      pill.className = 'status-pill pill-emerald';
      txt.textContent = 'UDP: CONNECTED';
    } else {
      pill.className = 'status-pill pill-muted';
      txt.textContent = 'UDP: DISCONNECTED';
    }
  }

  function updateAnchorPill(isLocked) {
    const pill = document.getElementById('pill-anchor');
    const txt = document.getElementById('txt-anchor');
    const hudAnchor = document.getElementById('hud-anchor-indicator');
    if (!pill || !txt) return;

    if (isLocked) {
      pill.className = 'status-pill pill-cyan';
      txt.textContent = 'AN-0: LOCKED (WORLD FIXED)';
      if (hudAnchor) {
        hudAnchor.textContent = 'FLOOR ANCHOR: LOCKED';
        hudAnchor.classList.add('locked');
      }
    } else {
      pill.className = 'status-pill pill-amber';
      txt.textContent = 'AN-0: SEARCHING TAG';
      if (hudAnchor) {
        hudAnchor.textContent = 'FLOOR ANCHOR: UNLOCKED (DRIFT PRONE)';
        hudAnchor.classList.remove('locked');
      }
    }
  }

  function updateModePill(isManual) {
    const pill = document.getElementById('pill-mode');
    const txt = document.getElementById('txt-mode');
    const btnModeText = document.getElementById('btn-mode-text');
    if (!pill || !txt) return;

    if (isManual) {
      pill.className = 'status-pill pill-amber';
      txt.textContent = 'MANUAL TELEOP';
      if (btnModeText) btnModeText.textContent = 'Switch to Auto';
    } else {
      pill.className = 'status-pill pill-emerald';
      txt.textContent = 'AUTONOMOUS PILOT';
      if (btnModeText) btnModeText.textContent = 'Switch to Manual';
    }
  }

  // 6. Hydrate Dashboard UI with Telemetry
  function hydrateDashboard(data) {
    // A. Header Status
    updateAnchorPill(data.anchor_locked);
    updateModePill(data.manual_mode);

    // B. Mission Status & Active Goal
    const missionStatusEl = document.getElementById('val-mission-status');
    const activeTargetEl = document.getElementById('val-active-target');

    if (missionStatusEl) {
      missionStatusEl.textContent = data.nav_status || 'STANDBY';
    }

    if (activeTargetEl) {
      if (data.custom_waypoint) {
        activeTargetEl.textContent = `Custom Waypoint (${data.custom_waypoint[0]}, ${data.custom_waypoint[1]})`;
      } else if (data.has_target && data.active_station) {
        const bayObj = data.bays ? data.bays[data.active_station] : null;
        activeTargetEl.textContent = bayObj ? `${data.active_station} (${bayObj.label})` : data.active_station;
      } else {
        activeTargetEl.textContent = 'None (Awaiting Mission)';
      }
    }

    // C. Warehouse Docking Bays List
    hydrateBaysList(data);

    // D. Custom Waypoint Card
    const customCard = document.getElementById('custom-waypoint-card');
    const customCoords = document.getElementById('custom-wp-coords');
    if (customCard && customCoords) {
      if (data.custom_waypoint) {
        customCard.style.display = 'flex';
        customCoords.textContent = `(${data.custom_waypoint[0]}, ${data.custom_waypoint[1]})`;
      } else {
        customCard.style.display = 'none';
      }
    }

    // E. Sonar Obstacle Sensor & Safety Gauge
    hydrateSonar(data.sonar_dist);

    // F. ESP32 Hardware Telemetry
    if (data.hardware_telemetry) {
      const telem = data.hardware_telemetry;
      const fsmEl = document.getElementById('val-fsm-state');
      const encLEl = document.getElementById('val-enc-left');
      const encREl = document.getElementById('val-enc-right');
      const heapEl = document.getElementById('val-free-heap');

      if (fsmEl) fsmEl.textContent = telem.state || 'STANDBY';
      if (encLEl) encLEl.textContent = `${telem.enc_l || 0} ticks`;
      if (encREl) encREl.textContent = `${telem.enc_r || 0} ticks`;
      if (heapEl) heapEl.textContent = `${Math.round((telem.heap || 0) / 1024)} KB`;
    }

    // G. Warehouse Tour / Milk-Run Telemetry
    hydrateTourUI(data);
  }

  // Render or Update Bays in Sidebar
  function hydrateBaysList(data) {
    const container = document.getElementById('bays-container');
    if (!container || !data.bays) return;

    const baysCurrentJson = JSON.stringify(Object.keys(data.bays));
    const activeStation = data.active_station;
    const isCustom = !!data.custom_waypoint;

    // Full rebuild only if keys changed
    if (baysCurrentJson !== lastBaysJson) {
      lastBaysJson = baysCurrentJson;
      container.innerHTML = '';

      let idx = 1;
      for (const [name, bay] of Object.entries(data.bays)) {
        const item = document.createElement('div');
        item.className = 'bay-item';
        item.id = `bay-item-${name.replace(/\s+/g, '-')}`;
        
        item.innerHTML = `
          <div class="bay-info">
            <span class="bay-id-tag">${idx}</span>
            <div class="bay-details">
              <span class="bay-name">${name}</span>
              <span class="bay-coords">${bay.label} &bull; (${bay.screen_pos[0]}, ${bay.screen_pos[1]})</span>
            </div>
          </div>
          <span class="bay-status-badge">READY</span>
        `;

        item.addEventListener('click', () => {
          fetch(`/api/select_station?name=${encodeURIComponent(name)}`, { method: 'POST' })
            .catch(err => console.error("Error selecting station:", err));
        });

        container.appendChild(item);
        idx++;
      }
    }

    // Dynamic Class Updates for Active State
    for (const [name, bay] of Object.entries(data.bays)) {
      const el = document.getElementById(`bay-item-${name.replace(/\s+/g, '-')}`);
      if (el) {
        const isActive = (activeStation === name && !isCustom && data.has_target);
        if (isActive) {
          el.classList.add('active');
          const badge = el.querySelector('.bay-status-badge');
          if (badge) badge.textContent = 'TARGET';
        } else {
          el.classList.remove('active');
          const badge = el.querySelector('.bay-status-badge');
          if (badge) badge.textContent = 'READY';
        }

        // Update coordinate text in case bay was dragged
        const coordsSpan = el.querySelector('.bay-coords');
        if (coordsSpan) {
          coordsSpan.textContent = `${bay.label} • (${bay.screen_pos[0]}, ${bay.screen_pos[1]})`;
        }
      }
    }
  }

  // Sonar Progress Bar & Warning Coloration
  function hydrateSonar(dist) {
    const distEl = document.getElementById('val-sonar-dist');
    const tagEl = document.getElementById('sonar-status-tag');
    const levelEl = document.getElementById('sonar-safety-level');
    const barEl = document.getElementById('sonar-gauge-bar');

    if (!distEl || !barEl) return;

    if (dist === null || dist === undefined || dist < 0) {
      distEl.textContent = '>300';
      if (tagEl) {
        tagEl.className = 'sonar-status-tag';
        tagEl.textContent = 'CORRIDOR CLEAR';
      }
      if (levelEl) {
        levelEl.style.color = '#10B981';
        levelEl.textContent = 'LAYER 0: SAFE';
      }
      barEl.style.width = '100%';
      return;
    }

    distEl.textContent = Math.round(dist);
    const pct = Math.max(0, Math.min(100, (dist / 100) * 100));
    barEl.style.width = `${pct}%`;

    if (dist <= 15) {
      if (tagEl) {
        tagEl.className = 'sonar-status-tag danger';
        tagEl.textContent = 'COLLISION WARNING (STOP)';
      }
      if (levelEl) {
        levelEl.style.color = '#F43F5E';
        levelEl.textContent = 'LAYER 3: CRITICAL OBSTACLE';
      }
    } else if (dist <= 30) {
      if (tagEl) {
        tagEl.className = 'sonar-status-tag warning';
        tagEl.textContent = 'OBSTACLE PROXIMITY';
      }
      if (levelEl) {
        levelEl.style.color = '#F59E0B';
        levelEl.textContent = 'LAYER 2: SLOW ZONE';
      }
    } else {
      if (tagEl) {
        tagEl.className = 'sonar-status-tag';
        tagEl.textContent = 'CORRIDOR CLEAR';
      }
      if (levelEl) {
        levelEl.style.color = '#10B981';
        levelEl.textContent = 'LAYER 0: SAFE';
      }
    }
  }

  // Hydrate Multi-Stop Warehouse Tour (Milk-Run) UI
  let lastTourQueueJson = '';
  function hydrateTourUI(data) {
    const tourCard = document.getElementById('tour-card');
    const tourBadge = document.getElementById('tour-badge');
    const modeLabel = document.getElementById('tour-mode-label');
    const stepCounter = document.getElementById('tour-step-counter');
    const stepperContainer = document.getElementById('tour-stepper');
    const countdownContainer = document.getElementById('tour-countdown-container');
    const countdownTimer = document.getElementById('tour-countdown-timer');
    const countdownBar = document.getElementById('tour-countdown-bar');
    const btnStart = document.getElementById('btn-start-tour');
    const btnAbort = document.getElementById('btn-abort-tour');

    if (!tourCard || !stepperContainer) return;

    const isTourActive = !!data.is_route_active;
    const queue = data.route_queue || [];
    const curIdx = data.route_index || 0;
    const dwellRemaining = data.dwell_remaining || 0;
    const dwellTotal = data.dwell_total || 5.0;
    const isDwelling = data.docking_phase === 'DWELLING' && dwellRemaining > 0;

    // Display sequence list (if route active, show active queue, else show default bays preview)
    let displayQueue = queue;
    if (!isTourActive || queue.length === 0) {
      if (data.bays && Object.keys(data.bays).length > 0) {
        displayQueue = Object.keys(data.bays);
        if (displayQueue.length > 1) {
          displayQueue = [...displayQueue, displayQueue[0]]; // return to dock
        }
      } else {
        displayQueue = ["Loading Dock", "Inspection Dock", "Bay 1 (Electronics)", "Bay 2 (Pharma)", "Loading Dock"];
      }
    }

    // Dynamic Stepper Pills update
    const currentQueueJson = JSON.stringify(displayQueue) + `_${isTourActive}_${curIdx}`;
    if (currentQueueJson !== lastTourQueueJson) {
      lastTourQueueJson = currentQueueJson;
      stepperContainer.innerHTML = '';

      displayQueue.forEach((stName, idx) => {
        const pill = document.createElement('div');
        pill.className = 'tour-step-pill';

        let shortName = stName;
        if (shortName.includes('(')) {
          shortName = shortName.split('(')[0].trim();
        }

        if (isTourActive) {
          if (idx < curIdx) {
            pill.classList.add('completed');
            pill.innerHTML = `<span class="step-num">✓</span><span>${shortName}</span>`;
          } else if (idx === curIdx) {
            pill.classList.add('current');
            pill.innerHTML = `<span class="step-num">${idx + 1}</span><span>${shortName}</span>`;
          } else {
            pill.innerHTML = `<span class="step-num">${idx + 1}</span><span>${shortName}</span>`;
          }
        } else {
          pill.innerHTML = `<span class="step-num">${idx + 1}</span><span>${shortName}</span>`;
        }

        stepperContainer.appendChild(pill);

        if (idx < displayQueue.length - 1) {
          const arrow = document.createElement('span');
          arrow.className = 'tour-step-arrow';
          arrow.textContent = '➔';
          stepperContainer.appendChild(arrow);
        }
      });
    }

    // Status & Badges
    if (isTourActive) {
      tourCard.classList.add('active');
      if (tourBadge) {
        tourBadge.textContent = isDwelling ? 'DWELLING' : 'TOUR ACTIVE';
      }
      if (modeLabel) {
        modeLabel.textContent = isDwelling ? 'DOCK DWELL & ACTION' : 'EN ROUTE';
        modeLabel.style.color = isDwelling ? '#F59E0B' : '#00F0FF';
      }
      if (stepCounter) {
        stepCounter.textContent = `STOP ${curIdx + 1} OF ${queue.length}`;
      }

      if (btnStart) btnStart.style.display = 'none';
      if (btnAbort) btnAbort.style.display = 'inline-flex';

      // Live Dwell Countdown
      if (isDwelling && countdownContainer && countdownTimer && countdownBar) {
        countdownContainer.style.display = 'flex';
        countdownTimer.textContent = `${dwellRemaining.toFixed(1)}s`;
        const pct = Math.max(0, Math.min(100, (dwellRemaining / dwellTotal) * 100));
        countdownBar.style.width = `${pct}%`;
      } else if (countdownContainer) {
        countdownContainer.style.display = 'none';
      }
    } else {
      tourCard.classList.remove('active');
      if (tourBadge) {
        tourBadge.textContent = 'READY';
      }
      if (modeLabel) {
        modeLabel.textContent = 'SEQUENCE READY';
        modeLabel.style.color = '#00F0FF';
      }
      if (stepCounter) {
        stepCounter.textContent = `STANDBY (${displayQueue.length} STOPS)`;
      }

      if (btnStart) btnStart.style.display = 'inline-flex';
      if (btnAbort) btnAbort.style.display = 'none';
      if (countdownContainer) countdownContainer.style.display = 'none';
    }
  }

  // 7. Tour Button Event Handlers
  const btnStartTour = document.getElementById('btn-start-tour');
  if (btnStartTour) {
    btnStartTour.addEventListener('click', () => {
      fetch('/api/route/start', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ dwell_sec: 5.0 })
      })
      .then(res => res.json())
      .then(data => console.log("[WMS] Tour started:", data))
      .catch(err => console.error("Error starting tour:", err));
    });
  }

  const btnAbortTour = document.getElementById('btn-abort-tour');
  if (btnAbortTour) {
    btnAbortTour.addEventListener('click', () => {
      fetch('/api/route/cancel', { method: 'POST' })
        .then(res => res.json())
        .then(data => console.log("[WMS] Tour aborted:", data))
        .catch(err => console.error("Error aborting tour:", err));
    });
  }

  // 8. Graceful Shutdown on Native Window Close
  window.addEventListener('beforeunload', () => {
    try {
      navigator.sendBeacon('/api/shutdown');
    } catch (e) {}
  });

  // 8. Start connection
  connectWebSocket();
});
