/**
 * ==============================================================================
 * VISION-GUIDED-INTRALOGISTICS-AMR FLEET CONTROLS & TELEOPERATION HANDLER
 * Continuous 10Hz Deadman-Safe Teleop, Pointer-Captured D-Pad & Accessible Dialogs
 * ==============================================================================
 */

class ControlsManager {
  constructor(options = {}) {
    this.onError = typeof options.onError === 'function' ? options.onError : () => {};
    this.bayNames = [];

    this.activeMovementKeys = new Set();
    this.activeDpadBtn = null;
    this.activeDpadPointerId = null;
    this.holdTimer = null;
    this.activeHoldCmd = null;
    this.resetConfirmTimer = null;
    this.resetConfirmArmed = false;

    this.keyMap = {
      w: { cmd: 'F', elId: 'key-w' },
      a: { cmd: 'L', elId: 'key-a' },
      s: { cmd: 'B', elId: 'key-s' },
      d: { cmd: 'R', elId: 'key-d' },
      arrowup: { cmd: 'F', elId: 'key-w' },
      arrowleft: { cmd: 'L', elId: 'key-a' },
      arrowdown: { cmd: 'B', elId: 'key-s' },
      arrowright: { cmd: 'R', elId: 'key-d' }
    };

    this.dialog = document.getElementById('save-bay-dialog');
    this.saveForm = document.getElementById('save-bay-form');
    this.inputBayName = document.getElementById('input-bay-name');
    this.inputBayLabel = document.getElementById('input-bay-label');
    this.saveHelper = document.getElementById('save-bay-helper');
    this.btnConfirmSave = document.getElementById('btn-confirm-save-bay');

    this.initKeyboard();
    this.initButtons();
    this.initDpad();
    this.initSaveBayDialog();
    this.initSafetyListeners();
  }

  setBayNames(names) {
    if (Array.isArray(names)) {
      this.bayNames = names;
    }
  }

  async postRequest(url, body = null) {
    const opts = { method: 'POST' };
    if (body !== null) {
      opts.headers = { 'Content-Type': 'application/json' };
      opts.body = JSON.stringify(body);
    }
    const res = await fetch(url, opts);
    const data = await res.json().catch(() => ({}));
    if (!res.ok || data.status === 'error') {
      throw new Error(data.message || `Request failed (${res.status}).`);
    }
    return data;
  }

  sendCommand(cmd) {
    this.postRequest(`/api/command?cmd=${encodeURIComponent(cmd)}`)
      .catch((err) => this.onError(err.message || `Failed to send command ${cmd}.`));
  }

  startHoldLoop(cmd) {
    this.activeHoldCmd = cmd;
    this.sendCommand(cmd);
    if (this.holdTimer) {
      clearInterval(this.holdTimer);
    }
    // 10 Hz hold heartbeat safely satisfies the ESP32 400 ms deadman failsafe
    this.holdTimer = setInterval(() => {
      if (this.activeHoldCmd) {
        this.sendCommand(this.activeHoldCmd);
      }
    }, 100);
  }

  stopHoldLoop(sendStop = true) {
    if (this.holdTimer) {
      clearInterval(this.holdTimer);
      this.holdTimer = null;
    }
    this.activeHoldCmd = null;
    if (sendStop) {
      this.sendCommand('S');
    }
  }

  clearAllInputsAndStop() {
    const hadMotion = this.activeMovementKeys.size > 0 || this.activeDpadBtn !== null || this.activeHoldCmd !== null;
    for (const key of this.activeMovementKeys) {
      const info = this.keyMap[key];
      if (info) {
        const el = document.getElementById(info.elId);
        if (el) el.classList.remove('pressed');
      }
    }
    this.activeMovementKeys.clear();

    if (this.activeDpadBtn) {
      this.activeDpadBtn.classList.remove('pressed');
      this.activeDpadBtn = null;
      this.activeDpadPointerId = null;
    }

    this.stopHoldLoop(hadMotion);
  }

  toggleMode() {
    this.clearAllInputsAndStop();
    this.postRequest('/api/toggle_mode')
      .catch((err) => this.onError(err.message || 'Could not toggle pilot mode.'));
  }

  resetGoal() {
    this.clearAllInputsAndStop();
    this.postRequest('/api/reset_goal')
      .catch((err) => this.onError(err.message || 'Emergency halt request failed.'));
  }

  selectBayByIndex(idx) {
    const name = this.bayNames[idx];
    if (!name) return;
    this.postRequest(`/api/select_station?name=${encodeURIComponent(name)}`)
      .catch((err) => this.onError(err.message || `Could not select ${name}.`));
  }

  openSaveBayDialog() {
    if (!this.dialog) return;
    const existingShort = new Set(
      this.bayNames.map((n) => (n.includes('(') ? n.split('(')[0].trim() : n).toLowerCase())
    );
    const existingFull = new Set(this.bayNames.map((n) => n.toLowerCase()));
    let nextIdx = this.bayNames.length + 1;
    while (
      existingShort.has(`bay ${nextIdx}`) ||
      existingFull.has(`bay ${nextIdx}`)
    ) {
      nextIdx += 1;
    }
    if (this.inputBayName) {
      this.inputBayName.value = `Bay ${nextIdx}`;
      this.inputBayName.removeAttribute('aria-invalid');
    }
    if (this.inputBayLabel) {
      this.inputBayLabel.value = '';
    }
    this.setSaveHelper('Saves the active floor waypoint to bays_config.json.', false);
    if (typeof this.dialog.showModal === 'function') {
      if (!this.dialog.open) this.dialog.showModal();
    } else {
      this.dialog.setAttribute('open', 'open');
    }
    if (this.inputBayName) {
      this.inputBayName.focus();
      this.inputBayName.select();
    }
  }

  closeSaveBayDialog() {
    if (!this.dialog) return;
    if (typeof this.dialog.close === 'function' && this.dialog.open) {
      this.dialog.close();
    } else {
      this.dialog.removeAttribute('open');
    }
  }

  setSaveHelper(message, isError) {
    if (!this.saveHelper) return;
    this.saveHelper.textContent = message;
    this.saveHelper.classList.toggle('is-error', !!isError);
  }

  initSaveBayDialog() {
    if (!this.dialog || !this.saveForm) return;

    const btnClose = document.getElementById('btn-close-save-dialog');
    const btnCancel = document.getElementById('btn-cancel-save-dialog');
    if (btnClose) btnClose.addEventListener('click', () => this.closeSaveBayDialog());
    if (btnCancel) btnCancel.addEventListener('click', () => this.closeSaveBayDialog());

    // Backdrop click closes dialog cleanly
    this.dialog.addEventListener('click', (e) => {
      if (e.target === this.dialog) {
        this.closeSaveBayDialog();
      }
    });

    if (this.inputBayName) {
      this.inputBayName.addEventListener('input', () => {
        if (this.inputBayName.value.trim().length > 0) {
          this.inputBayName.removeAttribute('aria-invalid');
          this.setSaveHelper('Saves the active floor waypoint to bays_config.json.', false);
        }
      });
    }

    this.saveForm.addEventListener('submit', async (e) => {
      e.preventDefault();
      const bayName = (this.inputBayName ? this.inputBayName.value : '').trim();
      const bayLabel = (this.inputBayLabel ? this.inputBayLabel.value : '').trim();

      if (!bayName) {
        if (this.inputBayName) {
          this.inputBayName.setAttribute('aria-invalid', 'true');
          this.inputBayName.focus();
        }
        this.setSaveHelper('Enter a station name before saving.', true);
        return;
      }

      if (this.btnConfirmSave) {
        this.btnConfirmSave.disabled = true;
        this.btnConfirmSave.textContent = 'Saving…';
      }

      try {
        await this.postRequest('/api/save_bay', { name: bayName, label: bayLabel });
        this.closeSaveBayDialog();
      } catch (err) {
        if (this.inputBayName) {
          this.inputBayName.setAttribute('aria-invalid', 'true');
          this.inputBayName.focus();
        }
        this.setSaveHelper(err.message || 'Could not save bay.', true);
      } finally {
        if (this.btnConfirmSave) {
          this.btnConfirmSave.disabled = false;
          this.btnConfirmSave.textContent = 'Save station';
        }
      }
    });
  }

  initKeyboard() {
    window.addEventListener('keydown', (e) => {
      if (this.dialog && this.dialog.open) return;
      const tag = e.target && e.target.tagName ? e.target.tagName.toUpperCase() : '';
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
      if (e.ctrlKey || e.metaKey || e.altKey) return;

      const key = e.key.toLowerCase();

      // Continuous Movement Keys (WASD / Arrow keys)
      if (this.keyMap[key]) {
        if (!e.repeat && !this.activeMovementKeys.has(key)) {
          const { cmd, elId } = this.keyMap[key];
          this.activeMovementKeys.add(key);
          const el = document.getElementById(elId);
          if (el) el.classList.add('pressed');
          this.startHoldLoop(cmd);
        }
        e.preventDefault();
        return;
      }

      // Emergency Halt: Space, X, Escape ALWAYS halt rover (even if a button holds focus)
      if (key === 'x' || key === 'escape' || key === ' ') {
        if (!e.repeat) {
          this.resetGoal();
        }
        e.preventDefault();
        return;
      }

      if (key === 't' && !e.repeat) {
        const btnAbort = document.getElementById('btn-abort-tour');
        if (btnAbort && !btnAbort.hidden) {
          btnAbort.click();
        } else {
          const btnStart = document.getElementById('btn-start-tour');
          if (btnStart && !btnStart.hidden) btnStart.click();
        }
        e.preventDefault();
      } else if (key === 'm' && !e.repeat) {
        this.toggleMode();
        e.preventDefault();
      } else if (key === 'e' && !e.repeat) {
        this.sendCommand('D');
        e.preventDefault();
      } else if (/^[1-9]$/.test(key) && !e.repeat) {
        this.selectBayByIndex(Number(key) - 1);
        e.preventDefault();
      }
    });

    window.addEventListener('keyup', (e) => {
      const key = e.key.toLowerCase();
      if (!this.keyMap[key] || !this.activeMovementKeys.has(key)) return;

      const { elId } = this.keyMap[key];
      this.activeMovementKeys.delete(key);
      const el = document.getElementById(elId);
      if (el) el.classList.remove('pressed');

      if (this.activeMovementKeys.size === 0) {
        this.stopHoldLoop(true);
      } else {
        const remainingKey = Array.from(this.activeMovementKeys).pop();
        if (this.keyMap[remainingKey]) {
          this.startHoldLoop(this.keyMap[remainingKey].cmd);
        }
      }
      e.preventDefault();
    });
  }

  initButtons() {
    const btnMode = document.getElementById('btn-toggle-mode');
    if (btnMode) btnMode.addEventListener('click', () => this.toggleMode());

    const btnEject = document.getElementById('btn-eject-cargo');
    if (btnEject) btnEject.addEventListener('click', () => this.sendCommand('D'));

    const btnReset = document.getElementById('btn-reset-goal');
    if (btnReset) btnReset.addEventListener('click', () => this.resetGoal());

    const btnSaveCustom = document.getElementById('btn-save-custom-bay');
    if (btnSaveCustom) btnSaveCustom.addEventListener('click', () => this.openSaveBayDialog());

    const btnResetBays = document.getElementById('btn-reset-bays');
    if (btnResetBays) {
      btnResetBays.addEventListener('click', async () => {
        if (!this.resetConfirmArmed) {
          this.resetConfirmArmed = true;
          btnResetBays.classList.add('confirming');
          btnResetBays.textContent = 'Confirm reset?';
          this.resetConfirmTimer = setTimeout(() => {
            this.resetConfirmArmed = false;
            btnResetBays.classList.remove('confirming');
            btnResetBays.textContent = 'Reset defaults';
          }, 4000);
          return;
        }

        clearTimeout(this.resetConfirmTimer);
        this.resetConfirmArmed = false;
        btnResetBays.classList.remove('confirming');
        btnResetBays.textContent = 'Reset defaults';
        btnResetBays.disabled = true;
        try {
          await this.postRequest('/api/reset_bays');
        } catch (err) {
          this.onError(err.message || 'Could not restore default bays.');
        } finally {
          btnResetBays.disabled = false;
        }
      });
    }
  }

  initDpad() {
    const dpadKeys = document.querySelectorAll('.dpad-key');
    dpadKeys.forEach((btn) => {
      const key = btn.getAttribute('data-key');
      if (!this.keyMap[key]) return;
      const cmd = this.keyMap[key].cmd;

      const startPress = (e) => {
        if (e.button !== 0 && e.pointerType === 'mouse') return;
        if (this.activeDpadPointerId !== null) return;
        e.preventDefault();
        this.activeDpadPointerId = e.pointerId;
        this.activeDpadBtn = btn;
        btn.classList.add('pressed');
        try {
          btn.setPointerCapture(e.pointerId);
        } catch (_) {}
        this.startHoldLoop(cmd);
      };

      const endPress = (e) => {
        if (e.pointerId !== this.activeDpadPointerId) return;
        e.preventDefault();
        try {
          if (btn.hasPointerCapture(e.pointerId)) {
            btn.releasePointerCapture(e.pointerId);
          }
        } catch (_) {}
        btn.classList.remove('pressed');
        this.activeDpadBtn = null;
        this.activeDpadPointerId = null;
        this.stopHoldLoop(true);
      };

      btn.addEventListener('pointerdown', startPress);
      btn.addEventListener('pointerup', endPress);
      btn.addEventListener('pointercancel', endPress);
      btn.addEventListener('lostpointercapture', endPress);
    });
  }

  initSafetyListeners() {
    window.addEventListener('blur', () => this.clearAllInputsAndStop());
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) {
        this.clearAllInputsAndStop();
      }
    });
  }
}

window.ControlsManager = ControlsManager;
