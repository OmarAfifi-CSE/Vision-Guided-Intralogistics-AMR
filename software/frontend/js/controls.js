/**
 * ==============================================================================
 * CYBER-AMR FLEET CONTROLS & TELEOPERATION HANDLER
 * Keyboard & Tactile D-Pad Teleoperation, Mode Toggles, and Actuation
 * ==============================================================================
 */

class ControlsManager {
  constructor() {
    this.activeMovementKeys = new Set();
    this.keyMap = {
      'w': { cmd: 'F', elId: 'key-w' },
      'a': { cmd: 'L', elId: 'key-a' },
      's': { cmd: 'B', elId: 'key-s' },
      'd': { cmd: 'R', elId: 'key-d' },
      'arrowup': { cmd: 'F', elId: 'key-w' },
      'arrowleft': { cmd: 'L', elId: 'key-a' },
      'arrowdown': { cmd: 'B', elId: 'key-s' },
      'arrowright': { cmd: 'R', elId: 'key-d' }
    };

    this.initKeyboard();
    this.initButtons();
    this.initDpad();
  }

  sendCommand(cmd) {
    fetch(`/api/command?cmd=${encodeURIComponent(cmd)}`, { method: 'POST' })
      .catch(err => console.error(`Command ${cmd} error:`, err));
  }

  toggleMode() {
    fetch('/api/toggle_mode', { method: 'POST' })
      .catch(err => console.error("Toggle mode error:", err));
  }

  resetGoal() {
    fetch('/api/reset_goal', { method: 'POST' })
      .catch(err => console.error("Reset goal error:", err));
  }

  saveCustomBay() {
    const bayName = prompt("Enter a name for this warehouse bay:", "Bay 5");
    if (!bayName) return;
    const label = prompt("Enter a department/label (e.g., Heavy Parts):", "General Storage") || "Custom";

    fetch('/api/save_bay', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ name: bayName, label: label })
    })
    .then(res => res.json())
    .then(data => {
      if (data.status === 'ok') {
        alert(`Station "${bayName}" saved successfully!`);
      }
    })
    .catch(err => console.error("Save bay error:", err));
  }

  initKeyboard() {
    window.addEventListener('keydown', (e) => {
      // Ignore if user is typing in an input
      if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA') return;

      const key = e.key.toLowerCase();

      // Movement Keys (WASD / Arrows)
      if (this.keyMap[key]) {
        if (!e.repeat) {
          const { cmd, elId } = this.keyMap[key];
          this.activeMovementKeys.add(key);
          const el = document.getElementById(elId);
          if (el) el.classList.add('pressed');
          this.sendCommand(cmd);
        }
        e.preventDefault();
        return;
      }

      // Hotkey Actions
      if (key === 't') {
        const btnAbort = document.getElementById('btn-abort-tour');
        if (btnAbort && btnAbort.style.display !== 'none') {
          btnAbort.click();
        } else {
          const btnStart = document.getElementById('btn-start-tour');
          if (btnStart) btnStart.click();
        }
        e.preventDefault();
      } else if (key === 'm') {
        this.toggleMode();
        e.preventDefault();
      } else if (key === 'e') {
        this.sendCommand('D'); // Eject Servo
        e.preventDefault();
      } else if (key === 'x' || key === 'escape') {
        this.resetGoal();
        e.preventDefault();
      } else if (['1', '2', '3', '4'].includes(key)) {
        // Quick select predefined bay
        const bayKey = `Bay ${key}`;
        fetch(`/api/select_station?name=${encodeURIComponent(bayKey)}`, { method: 'POST' })
          .catch(err => console.error("Select bay error:", err));
        e.preventDefault();
      }
    });

    window.addEventListener('keyup', (e) => {
      const key = e.key.toLowerCase();
      if (this.keyMap[key]) {
        const { elId } = this.keyMap[key];
        this.activeMovementKeys.delete(key);
        const el = document.getElementById(elId);
        if (el) el.classList.remove('pressed');

        // If no other directional key is held down, halt the motors
        if (this.activeMovementKeys.size === 0) {
          this.sendCommand('S');
        } else {
          // Send the command for the most recent key still active
          const lastKey = Array.from(this.activeMovementKeys).pop();
          if (this.keyMap[lastKey]) {
            this.sendCommand(this.keyMap[lastKey].cmd);
          }
        }
        e.preventDefault();
      }
    });
  }

  initButtons() {
    const btnMode = document.getElementById('btn-toggle-mode');
    if (btnMode) {
      btnMode.addEventListener('click', () => this.toggleMode());
    }

    const btnEject = document.getElementById('btn-eject-cargo');
    if (btnEject) {
      btnEject.addEventListener('click', () => this.sendCommand('D'));
    }

    const btnReset = document.getElementById('btn-reset-goal');
    if (btnReset) {
      btnReset.addEventListener('click', () => this.resetGoal());
    }

    const btnSaveCustom = document.getElementById('btn-save-custom-bay');
    if (btnSaveCustom) {
      btnSaveCustom.addEventListener('click', () => this.saveCustomBay());
    }
  }

  initDpad() {
    const dpadKeys = document.querySelectorAll('.dpad-key');
    dpadKeys.forEach(btn => {
      const key = btn.getAttribute('data-key');
      if (!this.keyMap[key]) return;
      const cmd = this.keyMap[key].cmd;

      const startPress = (e) => {
        e.preventDefault();
        btn.classList.add('pressed');
        this.sendCommand(cmd);
      };

      const endPress = (e) => {
        e.preventDefault();
        btn.classList.remove('pressed');
        this.sendCommand('S');
      };

      btn.addEventListener('mousedown', startPress);
      btn.addEventListener('mouseup', endPress);
      btn.addEventListener('mouseleave', endPress);
      btn.addEventListener('touchstart', startPress, { passive: false });
      btn.addEventListener('touchend', endPress, { passive: false });
    });
  }
}

window.ControlsManager = ControlsManager;
