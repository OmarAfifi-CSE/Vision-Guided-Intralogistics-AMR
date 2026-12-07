/**
 * ==============================================================================
 * VISION-GUIDED-INTRALOGISTICS-AMR SUPERVISORY STATION - MAIN CLIENT APPLICATION
 * High-frequency WebSocket Client, Honest Hardware Hydration & Safe DOM Sync
 * ==============================================================================
 */

document.addEventListener('DOMContentLoaded', () => {
  // 1. Inline Error Banner Controller
  const errorBanner = document.getElementById('error-banner');
  const errorBannerText = document.getElementById('error-banner-text');
  const btnRetryWs = document.getElementById('btn-retry-ws');
  const btnDismissError = document.getElementById('btn-dismiss-error');
  let errorDismissTimer = null;

  function reportError(message, options = {}) {
    if (!errorBanner || !errorBannerText) return;
    errorBannerText.textContent = message;
    errorBanner.hidden = false;
    if (btnRetryWs) btnRetryWs.hidden = !options.showRetry;

    if (errorDismissTimer) {
      clearTimeout(errorDismissTimer);
      errorDismissTimer = null;
    }
    if (!options.persistent) {
      errorDismissTimer = setTimeout(() => {
        errorBanner.hidden = true;
      }, 6000);
    }
  }

  function clearErrorBanner() {
    if (errorBanner) errorBanner.hidden = true;
    if (btnRetryWs) btnRetryWs.hidden = true;
  }

  if (btnDismissError) {
    btnDismissError.addEventListener('click', clearErrorBanner);
  }

  // 2. Initialize Subsystems
  const arenaCanvas = new ArenaCanvas('arena-canvas', { onError: reportError });
  const controls = new ControlsManager({ onError: reportError });

  // 3. Local Hydration Cache
  let lastBaysKeySig = '';
  let lastTourSig = '';
  let ws = null;
  let wsConnected = false;
  let reconnectInterval = 1000;
  let reconnectTimer = null;

  const FSM_LABELS = {
    STANDBY: 'Standby',
    NAVIGATING: 'Navigating',
    OBSTACLE_HALT: 'Obstacle halt',
    RADAR_SWEEP_L: 'Radar sweep L',
    RADAR_SWEEP_R: 'Radar sweep R',
    RADAR_EVAL: 'Radar evaluate',
    RADAR_REVERSE: 'Radar retreat',
    RADAR_PIVOT: 'Radar pivot',
    RADAR_CLEAR_FWD: 'Radar bypass',
    CARGO_EXTEND: 'Ejecting cargo',
    CARGO_RETRACT: 'Retracting arm'
  };

  // 4. Local Station Clock (with short timezone label)
  const clockEl = document.getElementById('clock-display');
  const timeFormatter = new Intl.DateTimeFormat(undefined, {
    hour: '2-digit',
    minute: '2-digit',
    second: '2-digit',
    hour12: false,
    timeZoneName: 'short'
  });

  function updateClock() {
    if (clockEl) {
      clockEl.textContent = timeFormatter.format(new Date());
    }
  }
  setInterval(updateClock, 1000);
  updateClock();

  // 5. WebSocket Telemetry Connection Loop
  function connectWebSocket() {
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
    if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) {
      return;
    }

    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const wsUrl = `${protocol}//${window.location.host}/ws/telemetry`;
    ws = new WebSocket(wsUrl);

    ws.onopen = () => {
      wsConnected = true;
      reconnectInterval = 1000;
      clearErrorBanner();
      updateLinkPill(true, false);
    };

    ws.onmessage = (event) => {
      try {
        const data = JSON.parse(event.data);
        arenaCanvas.updateState(data);
        hydrateDashboard(data);
      } catch (err) {
        console.error('[Vision-AMR WS] Telemetry parse error:', err);
      }
    };

    ws.onerror = () => {
      wsConnected = false;
      updateLinkPill(false, false);
    };

    ws.onclose = () => {
      wsConnected = false;
      updateLinkPill(false, false);
      resetTelemetryToOffline();
      reportError('Supervisory server telemetry disconnected. Retrying automatically.', {
        persistent: true,
        showRetry: true
      });
      reconnectTimer = setTimeout(connectWebSocket, reconnectInterval);
      reconnectInterval = Math.min(Math.round(reconnectInterval * 1.5), 5000);
    };
  }

  function resetTelemetryToOffline() {
    hydrateSonar(-1, false, 'STANDBY');
    const fsmEl = document.getElementById('val-fsm-state');
    const poseEl = document.getElementById('val-rover-pose');
    const yawEl = document.getElementById('val-rover-yaw');
    const heapEl = document.getElementById('val-free-heap');
    const missionEl = document.getElementById('val-mission-status');
    if (fsmEl) fsmEl.textContent = 'Offline';
    if (poseEl) poseEl.textContent = '--';
    if (yawEl) yawEl.textContent = '--';
    if (heapEl) heapEl.textContent = '-- KB';
    if (missionEl) missionEl.textContent = 'Server telemetry disconnected';
  }

  if (btnRetryWs) {
    btnRetryWs.addEventListener('click', () => {
      reconnectInterval = 1000;
      connectWebSocket();
    });
  }

  // 6. Honest Header Status Pills
  function updateLinkPill(isWsUp, isRoverOnline) {
    const pill = document.getElementById('pill-link');
    const txt = document.getElementById('txt-link');
    if (!pill || !txt) return;

    if (!isWsUp) {
      pill.className = 'status-pill pill-danger';
      txt.textContent = 'Server offline';
    } else if (isRoverOnline) {
      pill.className = 'status-pill pill-emerald';
      txt.textContent = 'Rover UDP: Online';
    } else {
      pill.className = 'status-pill pill-muted';
      txt.textContent = 'Rover UDP: Offline';
    }
  }

  function updateAnchorPill(isLocked) {
    const pill = document.getElementById('pill-anchor');
    const txt = document.getElementById('txt-anchor');
    const hudAnchor = document.getElementById('hud-anchor-indicator');
    if (!pill || !txt) return;

    if (isLocked) {
      pill.className = 'status-pill pill-cyan';
      txt.textContent = 'Anchor 0: Locked';
      if (hudAnchor) {
        hudAnchor.textContent = 'Floor anchor locked';
        hudAnchor.classList.add('locked');
      }
    } else {
      pill.className = 'status-pill pill-amber';
      txt.textContent = 'Anchor 0: Searching';
      if (hudAnchor) {
        hudAnchor.textContent = 'Floor anchor unlocked';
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
      txt.textContent = 'Manual teleop';
      if (btnModeText) btnModeText.textContent = 'Switch to auto';
    } else {
      pill.className = 'status-pill pill-cyan';
      txt.textContent = 'Autonomous pilot';
      if (btnModeText) btnModeText.textContent = 'Switch to manual';
    }
  }

  // 7. Full Dashboard Hydration
  function hydrateDashboard(data) {
    const telem = data.hardware_telemetry || {};
    const hwConnected = Boolean(telem.connected);

    // Header & Viewport Metadata
    updateAnchorPill(Boolean(data.anchor_locked));
    updateModePill(Boolean(data.manual_mode));
    updateLinkPill(wsConnected, hwConnected);

    const feedSourceEl = document.getElementById('hud-feed-source');
    if (feedSourceEl) {
      feedSourceEl.textContent = data.synthetic_mode ? 'Simulator feed' : 'Live camera feed';
    }

    // Mission Status & Active Destination (no duplicate department label)
    const missionStatusEl = document.getElementById('val-mission-status');
    const activeTargetEl = document.getElementById('val-active-target');

    if (missionStatusEl) {
      missionStatusEl.textContent = data.nav_status || 'Standing by';
    }

    if (activeTargetEl) {
      if (data.custom_waypoint) {
        activeTargetEl.textContent = `Waypoint (${data.custom_waypoint[0]}, ${data.custom_waypoint[1]})`;
      } else if (data.has_target && data.active_station) {
        activeTargetEl.textContent = data.active_station;
      } else {
        activeTargetEl.textContent = 'None (standby)';
      }
    }

    // Docking Bays List
    hydrateBaysList(data);

    // Custom Waypoint Inline Row
    const customRow = document.getElementById('custom-waypoint-card');
    const customCoords = document.getElementById('custom-wp-coords');
    if (customRow && customCoords) {
      if (data.custom_waypoint) {
        customRow.hidden = false;
        customCoords.textContent = `(${data.custom_waypoint[0]}, ${data.custom_waypoint[1]})`;
      } else {
        customRow.hidden = true;
      }
    }

    // Sonar Clearance & Brooks Subsumption Layer State
    hydrateSonar(data.sonar_dist, hwConnected, telem.state || 'STANDBY');

    // Rover Hardware & Overhead Pose Telemetry
    const fsmEl = document.getElementById('val-fsm-state');
    const poseEl = document.getElementById('val-rover-pose');
    const yawEl = document.getElementById('val-rover-yaw');
    const heapEl = document.getElementById('val-free-heap');

    if (fsmEl) {
      fsmEl.textContent = hwConnected
        ? (FSM_LABELS[telem.state] || telem.state || 'Standby')
        : 'Offline';
    }
    if (poseEl) {
      if (Array.isArray(data.rover_screen_pos) && data.rover_screen_pos.length >= 2) {
        poseEl.textContent = `${Math.round(data.rover_screen_pos[0])}, ${Math.round(data.rover_screen_pos[1])}`;
      } else {
        poseEl.textContent = '--';
      }
    }
    if (yawEl) {
      if (Array.isArray(data.rover_screen_pos) && typeof data.rover_screen_angle === 'number') {
        const deg = Math.round(data.rover_screen_angle);
        yawEl.textContent = `${deg >= 0 ? '+' : ''}${deg}°`;
      } else {
        yawEl.textContent = '--';
      }
    }
    if (heapEl) {
      heapEl.textContent = hwConnected && telem.heap > 0
        ? `${Math.round(telem.heap / 1024)} KB`
        : '-- KB';
    }

    // Warehouse Tour State
    hydrateTourUI(data);
  }

  // Safe DOM Builder for Docking Bays (zero innerHTML injection)
  function hydrateBaysList(data) {
    const container = document.getElementById('bays-container');
    if (!container || !data.bays) return;

    const bayEntries = Object.entries(data.bays);
    const bayNames = bayEntries.map(([name]) => name);
    controls.setBayNames(bayNames);

    const activeStation = data.active_station;
    const isCustom = Boolean(data.custom_waypoint);
    const sig = JSON.stringify(bayNames);

    if (sig !== lastBaysKeySig) {
      lastBaysKeySig = sig;
      container.replaceChildren();

      bayEntries.forEach(([name, bay], i) => {
        const wrap = document.createElement('div');
        wrap.className = 'bay-row-wrap';
        wrap.dataset.bayName = name;

        const btn = document.createElement('button');
        btn.type = 'button';
        btn.className = 'bay-item';
        btn.dataset.bayName = name;

        const info = document.createElement('div');
        info.className = 'bay-info';

        const idTag = document.createElement('span');
        idTag.className = 'bay-id-tag';
        idTag.textContent = String(i + 1);

        const details = document.createElement('div');
        details.className = 'bay-details';

        const nameSpan = document.createElement('span');
        nameSpan.className = 'bay-name';
        nameSpan.textContent = name;

        const coordsSpan = document.createElement('span');
        coordsSpan.className = 'bay-coords';
        coordsSpan.textContent = `(${bay.screen_pos[0]}, ${bay.screen_pos[1]})`;

        details.appendChild(nameSpan);
        details.appendChild(coordsSpan);
        info.appendChild(idTag);
        info.appendChild(details);

        const badge = document.createElement('span');
        badge.className = 'bay-status-badge';
        badge.textContent = 'Ready';

        btn.appendChild(info);
        btn.appendChild(badge);
        btn.addEventListener('click', () => {
          fetch(`/api/select_station?name=${encodeURIComponent(name)}`, { method: 'POST' })
            .then(async (res) => {
              const resData = await res.json().catch(() => ({}));
              if (!res.ok || resData.status === 'error') {
                throw new Error(resData.message || `Could not select ${name}.`);
              }
            })
            .catch((err) => reportError(err.message || 'Could not select station.'));
        });

        wrap.appendChild(btn);

        // Allow removing extra/custom stations cleanly while keeping at least 1 station
        if (bayEntries.length > 1) {
          const delBtn = document.createElement('button');
          delBtn.type = 'button';
          delBtn.className = 'btn-delete-bay';
          delBtn.setAttribute('aria-label', `Remove ${name}`);
          delBtn.title = `Remove ${name}`;
          delBtn.innerHTML =
            '<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.75" aria-hidden="true">' +
            '<line x1="6" y1="6" x2="18" y2="18"></line><line x1="18" y1="6" x2="6" y2="18"></line>' +
            '</svg>';
          delBtn.addEventListener('click', () => {
            delBtn.disabled = true;
            fetch(`/api/delete_bay?name=${encodeURIComponent(name)}`, { method: 'POST' })
              .then(async (res) => {
                const resData = await res.json().catch(() => ({}));
                if (!res.ok || resData.status === 'error') {
                  throw new Error(resData.message || `Could not remove ${name}.`);
                }
              })
              .catch((err) => {
                delBtn.disabled = false;
                reportError(err.message || 'Could not remove station.');
              });
          });
          wrap.appendChild(delBtn);
        }

        container.appendChild(wrap);
      });
    }

    // Update active state and live dragged coordinates without rebuilding DOM
    const rows = container.querySelectorAll('.bay-item');
    rows.forEach((btn) => {
      const name = btn.dataset.bayName;
      const bay = data.bays[name];
      if (!bay) return;

      const isActive = activeStation === name && !isCustom && Boolean(data.has_target);
      btn.classList.toggle('active', isActive);
      btn.setAttribute('aria-pressed', isActive ? 'true' : 'false');

      const badge = btn.querySelector('.bay-status-badge');
      if (badge) badge.textContent = isActive ? 'Target' : 'Ready';

      const coordsSpan = btn.querySelector('.bay-coords');
      if (coordsSpan) {
        coordsSpan.textContent = `(${bay.screen_pos[0]}, ${bay.screen_pos[1]})`;
      }
    });
  }

  // Honest Sonar Hydration & Transform-Only Scale Bar
  function hydrateSonar(dist, hwConnected, hwState = 'STANDBY') {
    const distEl = document.getElementById('val-sonar-dist');
    const tagEl = document.getElementById('sonar-status-tag');
    const levelEl = document.getElementById('sonar-safety-level');
    const barEl = document.getElementById('sonar-gauge-bar');

    if (!distEl || !barEl) return;

    if (!hwConnected || dist === null || dist === undefined || dist < 0) {
      distEl.textContent = '--';
      if (tagEl) {
        tagEl.className = 'sonar-status-tag offline';
        tagEl.textContent = 'Rover offline';
      }
      if (levelEl) {
        levelEl.className = 'sonar-safety-level';
        levelEl.textContent = 'Awaiting link';
      }
      barEl.className = 'gauge-fill offline';
      barEl.style.transform = 'scaleX(0)';
      return;
    }

    const isRadarEscape = typeof hwState === 'string' && hwState.startsWith('RADAR_');
    const isLayer0Halt = hwState === 'OBSTACLE_HALT' || dist < 18;

    if (dist >= 300) {
      distEl.textContent = '>300';
      if (tagEl) {
        tagEl.className = isRadarEscape ? 'sonar-status-tag warning' : 'sonar-status-tag';
        tagEl.textContent = isRadarEscape ? 'Radar sweep' : 'Corridor clear';
      }
      if (levelEl) {
        levelEl.className = isRadarEscape ? 'sonar-safety-level warning' : 'sonar-safety-level safe';
        levelEl.textContent = isRadarEscape ? 'Layer 1: Radar escape' : 'Layer 0: Clear';
      }
      barEl.className = isRadarEscape ? 'gauge-fill warning' : 'gauge-fill';
      barEl.style.transform = 'scaleX(1)';
      return;
    }

    distEl.textContent = String(Math.round(dist));
    const ratio = Math.max(0.03, Math.min(1, dist / 100));
    barEl.style.transform = `scaleX(${ratio.toFixed(3)})`;

    if (isLayer0Halt) {
      if (tagEl) {
        tagEl.className = 'sonar-status-tag danger';
        tagEl.textContent = 'Collision halt';
      }
      if (levelEl) {
        levelEl.className = 'sonar-safety-level danger';
        levelEl.textContent = 'Layer 0: Reflex halt';
      }
      barEl.className = 'gauge-fill danger';
    } else if (isRadarEscape) {
      if (tagEl) {
        tagEl.className = 'sonar-status-tag warning';
        tagEl.textContent = 'Radar sweep';
      }
      if (levelEl) {
        levelEl.className = 'sonar-safety-level warning';
        levelEl.textContent = 'Layer 1: Radar escape';
      }
      barEl.className = 'gauge-fill warning';
    } else if (dist <= 30) {
      if (tagEl) {
        tagEl.className = 'sonar-status-tag warning';
        tagEl.textContent = 'Obstacle proximity';
      }
      if (levelEl) {
        levelEl.className = 'sonar-safety-level warning';
        levelEl.textContent = 'Proximity caution';
      }
      barEl.className = 'gauge-fill warning';
    } else {
      if (tagEl) {
        tagEl.className = 'sonar-status-tag';
        tagEl.textContent = 'Corridor clear';
      }
      if (levelEl) {
        levelEl.className = 'sonar-safety-level safe';
        levelEl.textContent = 'Layer 0: Clear';
      }
      barEl.className = 'gauge-fill';
    }
  }

  // Safe DOM Builder for Multi-Stop Warehouse Tour (Synced with Backend Sequence)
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
    const dwellSelect = document.getElementById('tour-dwell-select');

    if (!tourCard || !stepperContainer) return;

    const isTourActive = Boolean(data.is_route_active);
    const queue = Array.isArray(data.route_queue) ? data.route_queue : [];
    const preview = Array.isArray(data.default_route_preview) ? data.default_route_preview : [];
    const curIdx = data.route_index || 0;
    const dwellRemaining = data.dwell_remaining || 0;
    const dwellTotal = data.dwell_total || 5.0;
    const isDwelling = data.docking_phase === 'DWELLING' && dwellRemaining > 0;

    let displayQueue = isTourActive && queue.length > 0 ? queue : preview;
    if (displayQueue.length === 0 && data.bays) {
      const names = Object.keys(data.bays);
      displayQueue = names.length > 1 ? [...names, names[0]] : names;
    }

    const sig = `${JSON.stringify(displayQueue)}|${isTourActive}|${curIdx}`;
    if (sig !== lastTourSig) {
      lastTourSig = sig;
      stepperContainer.replaceChildren();

      displayQueue.forEach((stName, idx) => {
        const pill = document.createElement('div');
        pill.className = 'tour-step-pill';

        const shortName = (stName.includes('(') ? stName.split('(')[0].trim() : '') || stName;
        const numSpan = document.createElement('span');
        numSpan.className = 'step-num';
        const labelSpan = document.createElement('span');
        labelSpan.textContent = shortName;

        if (isTourActive && idx < curIdx) {
          pill.classList.add('completed');
          numSpan.textContent = '✓';
        } else if (isTourActive && idx === curIdx) {
          pill.classList.add('current');
          numSpan.textContent = String(idx + 1);
        } else {
          numSpan.textContent = String(idx + 1);
        }

        pill.appendChild(numSpan);
        pill.appendChild(labelSpan);
        stepperContainer.appendChild(pill);

        if (idx < displayQueue.length - 1) {
          const sep = document.createElement('span');
          sep.className = 'tour-step-arrow';
          sep.setAttribute('aria-hidden', 'true');
          sep.innerHTML =
            '<svg width="10" height="10" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.75">' +
            '<polyline points="6 3 11 8 6 13"></polyline></svg>';
          stepperContainer.appendChild(sep);
        }
      });
    }

    if (dwellSelect) dwellSelect.disabled = isTourActive;

    if (isTourActive) {
      tourCard.classList.add('active');
      if (tourBadge) {
        tourBadge.textContent = isDwelling ? 'Dwelling' : 'Active';
        tourBadge.className = isDwelling ? 'card-badge card-badge-accent' : 'card-badge card-badge-ok';
      }
      if (modeLabel) {
        modeLabel.textContent = isDwelling ? 'Station dwell' : 'En route';
        modeLabel.classList.toggle('dwelling', isDwelling);
      }
      if (stepCounter) {
        stepCounter.textContent = `Stop ${curIdx + 1} of ${queue.length}`;
      }
      if (btnStart) btnStart.hidden = true;
      if (btnAbort) btnAbort.hidden = false;

      if (isDwelling && countdownContainer && countdownTimer && countdownBar) {
        countdownContainer.hidden = false;
        countdownTimer.textContent = `${dwellRemaining.toFixed(1)} s`;
        const ratio = Math.max(0, Math.min(1, dwellRemaining / dwellTotal));
        countdownBar.style.transform = `scaleX(${ratio.toFixed(3)})`;
      } else if (countdownContainer) {
        countdownContainer.hidden = true;
      }
    } else {
      tourCard.classList.remove('active');
      if (tourBadge) {
        tourBadge.textContent = 'Ready';
        tourBadge.className = 'card-badge';
      }
      if (modeLabel) {
        modeLabel.textContent = 'Sequence ready';
        modeLabel.classList.remove('dwelling');
      }
      if (stepCounter) {
        stepCounter.textContent = `${displayQueue.length} stops`;
      }
      if (btnStart) btnStart.hidden = false;
      if (btnAbort) btnAbort.hidden = true;
      if (countdownContainer) countdownContainer.hidden = true;
    }
  }

  // 8. Tour Control Handlers
  const btnStartTour = document.getElementById('btn-start-tour');
  const dwellSelectEl = document.getElementById('tour-dwell-select');
  if (btnStartTour) {
    btnStartTour.addEventListener('click', () => {
      const dwellVal = dwellSelectEl ? Number(dwellSelectEl.value) : 5.0;
      btnStartTour.disabled = true;
      fetch('/api/route/start', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ dwell_sec: Number.isFinite(dwellVal) ? dwellVal : 5.0 })
      })
        .then(async (res) => {
          const data = await res.json().catch(() => ({}));
          if (!res.ok || data.status === 'error') {
            throw new Error(data.message || 'Could not start warehouse tour.');
          }
        })
        .catch((err) => reportError(err.message || 'Error starting warehouse tour.'))
        .finally(() => {
          btnStartTour.disabled = false;
        });
    });
  }

  const btnAbortTour = document.getElementById('btn-abort-tour');
  if (btnAbortTour) {
    btnAbortTour.addEventListener('click', () => {
      btnAbortTour.disabled = true;
      fetch('/api/route/cancel', { method: 'POST' })
        .then(async (res) => {
          if (!res.ok) throw new Error('Could not abort tour.');
        })
        .catch((err) => reportError(err.message || 'Error aborting tour.'))
        .finally(() => {
          btnAbortTour.disabled = false;
        });
    });
  }

  // 9. Attach Live MJPEG Stream After Document Load (Prevents Infinite Browser Spinner / Load Hang)
  const videoStreamEl = document.getElementById('video-stream');
  function attachLiveVideoStream() {
    if (!videoStreamEl) return;
    videoStreamEl.onerror = () => {
      setTimeout(() => {
        videoStreamEl.src = `/video_feed?t=${Date.now()}`;
      }, 1500);
    };
    videoStreamEl.src = '/video_feed';
  }

  if (document.readyState === 'complete') {
    setTimeout(attachLiveVideoStream, 700);
  } else {
    window.addEventListener('load', () => setTimeout(attachLiveVideoStream, 700), { once: true });
  }

  // 10. Start Telemetry Stream (No beforeunload server kill — F5 refreshes safely!)
  connectWebSocket();
});
