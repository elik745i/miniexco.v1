// --- ROBOT CONFIG TAB LOGIC ---

const MODEL_AXIS_IDS = { x: "modelRotX", y: "modelRotY", z: "modelRotZ" };
const MODEL_AXIS_KEYS = { x: "ModelRotX", y: "ModelRotY", z: "ModelRotZ" };
const MODEL_AXIS_MAP_IDS = { x: "modelAxisSelectX", y: "modelAxisSelectY", z: "modelAxisSelectZ" };
const MODEL_AXIS_MAP_KEYS = { x: "ModelAxisX", y: "ModelAxisY", z: "ModelAxisZ" };
const MODEL_AXIS_CHOICES = ["x", "y", "z"];
const MODEL_AXIS_CODE = { x: 0, y: 1, z: 2 };
const MODEL_AXIS_FROM_CODE = { 0: "x", 1: "y", 2: "z" };
const MODEL_DIR_IDS = {
	x: { cw: "modelDirXcw", ccw: "modelDirXccw" },
	y: { cw: "modelDirYcw", ccw: "modelDirYccw" },
	z: { cw: "modelDirZcw", ccw: "modelDirZccw" }
};
const MODEL_DIR_KEYS = { x: "ModelDirX", y: "ModelDirY", z: "ModelDirZ" };

window.cachedModelOrientation = window.cachedModelOrientation || { x: 0, y: 0, z: 0 };
window.cachedModelOrientationDir = window.cachedModelOrientationDir || { x: 1, y: 1, z: 1 };
window.cachedModelAxisMap = window.cachedModelAxisMap || { x: "x", y: "y", z: "z" };

function saveRobotConfig() {
	const left = document.getElementById("gpioLeft").value;
	const right = document.getElementById("gpioRight").value;
	const servo = document.getElementById("gpioServo").value;

	if (!validateModelAxisMapping({ warn: true })) {
		return;
	}

	const payload = `GPIO,Left,${left};Right,${right};Servo,${servo}`;
	if (websocketCarInput && websocketCarInput.readyState === WebSocket.OPEN) {
		websocketCarInput.send(payload);
		showToast("✅ GPIO config sent");
	} else {
		showToast("❌ WebSocket not connected", true);
	}

	["x","y","z"].forEach(axis => {
		const key = MODEL_AXIS_KEYS[axis];
		const val = window.cachedModelOrientation?.[axis];
		if (!key || typeof val !== "number" || Number.isNaN(val)) return;
		sendButtonInput(key, val);
	});

	["x","y","z"].forEach(axis => {
		const key = MODEL_DIR_KEYS[axis];
		const val = window.cachedModelOrientationDir?.[axis];
		if (!key || typeof val !== "number" || Number.isNaN(val)) return;
		sendButtonInput(key, val);
	});

	["x","y","z"].forEach(axis => {
		const key = MODEL_AXIS_MAP_KEYS[axis];
		if (!key) return;
		const map = window.cachedModelAxisMap || {};
		const choice = map[axis] || axis;
		const code = (choice in MODEL_AXIS_CODE) ? MODEL_AXIS_CODE[choice] : MODEL_AXIS_CODE[axis];
		sendButtonInput(key, code);
	});
}


window.initRobotConfigTab = function() {
  // Dark Mode
  const darkToggle = document.getElementById("darkToggle");
  if (darkToggle) {
    darkToggle.checked = (localStorage.getItem("darkMode") === "1");
    darkToggle.onchange = function() {
      toggleDarkMode(this.checked);
    };
  }

  // Horizontal Screen
  const horizontalToggle = document.getElementById("horizontalToggle");
  if (horizontalToggle) {
    horizontalToggle.onchange = function() {
      sendButtonInput("Switch", this.checked ? 1 : 0);
    };
  }

  // Hold Bucket
  const holdBucketSwitch = document.getElementById("holdBucketToggle");
  if (holdBucketSwitch) {
    holdBucketSwitch.onchange = function() {
      sendButtonInput("HoldBucket", this.checked ? 1 : 0);
    };
  }

  // Hold Aux
  const holdAuxSwitch = document.getElementById("holdAuxToggle");
  if (holdAuxSwitch) {
    holdAuxSwitch.onchange = function() {
      sendButtonInput("HoldAux", this.checked ? 1 : 0);
    };
  }

	// Record Telemetry
	const recordTelemetrySwitch = document.getElementById("recordTelemetryToggle");
	if (recordTelemetrySwitch) {
		recordTelemetrySwitch.onchange = function() {
			sendButtonInput("RecordTelemetry", this.checked ? 1 : 0);
		};
	}

	// System Sounds Toggle
	const systemSoundsToggle = document.getElementById("systemSoundsToggle");
	if (systemSoundsToggle) {
		if (typeof window.cachedSystemSounds === "boolean") {
			systemSoundsToggle.checked = window.cachedSystemSounds;
		}
		systemSoundsToggle.onchange = function () {
			const nextState = !!this.checked;
			window.cachedSystemSounds = nextState;
			sendButtonInput("SystemSounds", nextState ? 1 : 0);
		};
	}

	// System Volume Slider
	const systemVolume = document.getElementById("systemVolume");
	const systemVolumeLabel = document.getElementById("systemVolumeLabel");
	if (systemVolume && systemVolumeLabel) {
		if (typeof window.cachedSystemVolume !== "undefined") {
			systemVolume.value = window.cachedSystemVolume;
			systemVolumeLabel.innerText = window.cachedSystemVolume;
		}
		systemVolume.oninput = function () {
			const val = this.value;
			window.cachedSystemVolume = val;
			systemVolumeLabel.innerText = val;
			sendButtonInput("SystemVolume", val);
		};
	}

	paintRobotAudioControls();

	["x","y","z"].forEach(axis => {
		const inputId = MODEL_AXIS_IDS[axis];
		const input = document.getElementById(inputId);
		if (!input) return;

		const cached = window.cachedModelOrientation?.[axis];
		if (typeof cached === "number" && !Number.isNaN(cached)) {
			input.value = cached;
		}

		if (!input.dataset.bound) {
			input.dataset.bound = "1";
			const handler = () => handleModelOrientationInput(axis, input.value);
			input.addEventListener("change", handler);
			input.addEventListener("blur", handler);
		}

		const dirIds = MODEL_DIR_IDS[axis];
		const cwBox = dirIds ? document.getElementById(dirIds.cw) : null;
		const ccwBox = dirIds ? document.getElementById(dirIds.ccw) : null;
		if (cwBox && !cwBox.dataset.bound) {
			cwBox.dataset.bound = "1";
			cwBox.addEventListener("change", () => handleModelDirectionInput(axis, 1));
		}
		if (ccwBox && !ccwBox.dataset.bound) {
			ccwBox.dataset.bound = "1";
			ccwBox.addEventListener("change", () => handleModelDirectionInput(axis, -1));
		}

		const selectId = MODEL_AXIS_MAP_IDS[axis];
		const select = selectId ? document.getElementById(selectId) : null;
		if (select) {
			const cached = window.cachedModelAxisMap?.[axis];
			const normalized = normalizeAxisChoice(
				typeof cached === "undefined" ? axis : cached,
				axis
			);
			select.value = normalized;
			if (!select.dataset.bound) {
				select.dataset.bound = "1";
				select.addEventListener("change", () => {
					setModelAxisMapping(axis, select.value);
				});
			}
		}
	});

	paintModelDirectionControls();
	paintModelAxisSelects();
	validateModelAxisMapping();
};

	// Refresh from backend to ensure latest values (in case modal opened early)
	try {
		fetch('/getsettings').then(r => r.json()).then(data => {
			if (typeof data.SystemSounds !== 'undefined') {
				window.cachedSystemSounds = (data.SystemSounds == 1);
			}
			if (typeof data.SystemVolume !== 'undefined') {
				window.cachedSystemVolume = data.SystemVolume;
			}
			if (typeof data.ModelRotX !== 'undefined') {
				setModelOrientationValue('x', data.ModelRotX);
			}
			if (typeof data.ModelRotY !== 'undefined') {
				setModelOrientationValue('y', data.ModelRotY);
			}
			if (typeof data.ModelRotZ !== 'undefined') {
				setModelOrientationValue('z', data.ModelRotZ);
			}
			if (typeof data.ModelDirX !== 'undefined') {
				setModelDirectionValue('x', data.ModelDirX);
			}
			if (typeof data.ModelDirY !== 'undefined') {
				setModelDirectionValue('y', data.ModelDirY);
			}
			if (typeof data.ModelDirZ !== 'undefined') {
				setModelDirectionValue('z', data.ModelDirZ);
			}
			let axisUpdated = false;
			if (typeof data.ModelAxisX !== 'undefined') {
				setModelAxisMapping('x', data.ModelAxisX, { skipValidation: true, skipApply: true, updateSelect: false });
				axisUpdated = true;
			}
			if (typeof data.ModelAxisY !== 'undefined') {
				setModelAxisMapping('y', data.ModelAxisY, { skipValidation: true, skipApply: true, updateSelect: false });
				axisUpdated = true;
			}
			if (typeof data.ModelAxisZ !== 'undefined') {
				setModelAxisMapping('z', data.ModelAxisZ, { skipValidation: true, skipApply: true, updateSelect: false });
				axisUpdated = true;
			}
			paintRobotAudioControls();
			paintModelDirectionControls();
			if (axisUpdated) {
				paintModelAxisSelects();
				if (typeof window.applyModelOrientationOffsets === "function") {
					window.applyModelOrientationOffsets();
				}
				if (typeof window.update3DOrientation === "function") {
					const roll = (typeof window.rollDeg === "number") ? window.rollDeg : 0;
					const pitch = (typeof window.pitchDeg === "number") ? window.pitchDeg : 0;
					const heading = (typeof window.headingDeg === "number") ? window.headingDeg : 0;
					window.update3DOrientation(roll, pitch, heading);
				}
			} else {
				validateModelAxisMapping();
			}
		}).catch(() => {});
	} catch (e) {}


function paintRobotAudioControls() {
	const toggle = document.getElementById("systemSoundsToggle");
	if (toggle && typeof window.cachedSystemSounds === "boolean") {
		toggle.checked = window.cachedSystemSounds;
	}
	const volume = document.getElementById("systemVolume");
	const label = document.getElementById("systemVolumeLabel");
	if (volume && label) {
		let val;
		if (typeof window.cachedSystemVolume !== "undefined") {
			val = parseInt(window.cachedSystemVolume, 10);
		} else {
			val = parseInt(volume.value, 10);
		}
		if (Number.isNaN(val)) val = 0;
		volume.value = val;
		label.innerText = val;
	}
}

window.paintRobotAudioControls = paintRobotAudioControls;

function handleModalWebSocketMessage(key, value) {
	if (key === "darkMode") {
		const darkToggle = document.getElementById('darkToggle');
		if (darkToggle) darkToggle.checked = (value == "1");
		toggleDarkMode(value == "1");
	}
	if (key === "holdBucket") {
		const el = document.getElementById('holdBucketToggle');
		if (el) el.checked = (value == "1");
	}
	if (key === "holdAux") {
		const el = document.getElementById('holdAuxToggle');
		if (el) el.checked = (value == "1");
	}
	if (key === "horizontalScreen") {
		const el = document.getElementById('horizontalToggle');
		if (el) el.checked = (value == "1");
	}
	if (key === "SystemSounds") {
		window.cachedSystemSounds = (value == "1");
		const el = document.getElementById('systemSoundsToggle');
		if (el) el.checked = window.cachedSystemSounds;
		paintRobotAudioControls();
	}
	if (key === "SystemVolume") {
		window.cachedSystemVolume = value;
		const el = document.getElementById('systemVolume');
		const label = document.getElementById('systemVolumeLabel');
		if (el) el.value = value;
		if (label) label.innerText = value;
		paintRobotAudioControls();
	}
	if (key === "RecordTelemetry") {
		const el = document.getElementById('recordTelemetryToggle');
		if (el) el.checked = (value == "1");
	}
	if (key === "ModelRotX" || key === "ModelRotY" || key === "ModelRotZ") {
		const axis = key === "ModelRotX" ? "x" : (key === "ModelRotY" ? "y" : "z");
		setModelOrientationValue(axis, value);
	}
	if (key === "ModelDirX" || key === "ModelDirY" || key === "ModelDirZ") {
		const axis = key === "ModelDirX" ? "x" : (key === "ModelDirY" ? "y" : "z");
		setModelDirectionValue(axis, value);
	}
	if (key === "ModelAxisX" || key === "ModelAxisY" || key === "ModelAxisZ") {
		const axis = key === "ModelAxisX" ? "x" : (key === "ModelAxisY" ? "y" : "z");
		setModelAxisMapping(axis, value);
	}
}



window.toggleDarkMode = function(isDark) {
	// Always safe
	document.body.classList.toggle("dark", isDark);

	// Only toggle if present (null check)
	[".left", ".right", ".header"].forEach(sel => {
	const el = document.querySelector(sel);
	if (el) el.classList.toggle("dark", isDark);
	});

	localStorage.setItem("darkMode", isDark ? "1" : "0");
	if (window.websocketCarInput && websocketCarInput.readyState === WebSocket.OPEN) {
	websocketCarInput.send("DarkMode," + (isDark ? 1 : 0));
	}
};



function syncDarkToggleCheckbox() {
	const darkToggle = document.getElementById("darkToggle");
	if (darkToggle) {
	darkToggle.checked = (localStorage.getItem("darkMode") === "1");
	}
}

function sanitizeModelOrientationValue(raw) {
	const num = parseFloat(raw);
	if (Number.isNaN(num)) return 0;
	const clamped = Math.max(-360, Math.min(360, Math.round(num)));
	return clamped;
}

function setModelOrientationValue(axis, value) {
	const target = sanitizeModelOrientationValue(value);
	window.cachedModelOrientation = window.cachedModelOrientation || { x: 0, y: 0, z: 0 };
	const previous = window.cachedModelOrientation[axis];
	window.cachedModelOrientation[axis] = target;

	const inputId = MODEL_AXIS_IDS[axis];
	if (inputId) {
		const input = document.getElementById(inputId);
		if (input) {
			input.value = target;
		}
	}

	if (typeof window.applyModelOrientationOffsets === "function") {
		window.applyModelOrientationOffsets();
	}

	return { target, previous };
}

function sendModelOrientation(axis, value) {
	const key = MODEL_AXIS_KEYS[axis];
	if (!key) return;
	sendButtonInput(key, value);
}

function handleModelOrientationInput(axis, rawValue) {
	const result = setModelOrientationValue(axis, rawValue);
	if (result.previous === result.target) return;
	sendModelOrientation(axis, result.target);
}

window.swapModelOrientation = function(axis) {
	const current = window.cachedModelOrientation?.[axis];
	const currentVal = (typeof current === "number" && !Number.isNaN(current)) ? current : 0;
	const nextVal = currentVal === 0 ? 0 : -currentVal;
	const result = setModelOrientationValue(axis, nextVal);
	sendModelOrientation(axis, result.target);
};

function coerceModelDirection(value) {
	if (typeof value === "string") {
		const lower = value.toLowerCase();
		if (lower === "ccw" || lower === "-1") return -1;
		return 1;
	}
	const num = parseInt(value, 10);
	if (Number.isNaN(num)) return 1;
	return num < 0 ? -1 : 1;
}

function setModelDirectionValue(axis, value) {
	const dir = coerceModelDirection(value);
	window.cachedModelOrientationDir = window.cachedModelOrientationDir || { x: 1, y: 1, z: 1 };
	const previous = window.cachedModelOrientationDir[axis] ?? 1;
	window.cachedModelOrientationDir[axis] = dir;

	paintModelDirectionControls();

	if (typeof window.applyModelOrientationOffsets === "function") {
		window.applyModelOrientationOffsets();
	}

	return { target: dir, previous };
}

function sendModelDirection(axis, value) {
	const key = MODEL_DIR_KEYS[axis];
	if (!key) return;
	sendButtonInput(key, value);
}

function handleModelDirectionInput(axis, rawValue) {
	const result = setModelDirectionValue(axis, rawValue);
	if (result.previous === result.target) return;
	sendModelDirection(axis, result.target);
}

function paintModelDirectionControls() {
	const dirs = window.cachedModelOrientationDir || { x: 1, y: 1, z: 1 };
	["x","y","z"].forEach(axis => {
		const dirIds = MODEL_DIR_IDS[axis];
		if (!dirIds) return;
		const cwBox = document.getElementById(dirIds.cw);
		const ccwBox = document.getElementById(dirIds.ccw);
		const value = dirs[axis] ?? 1;
		if (cwBox) cwBox.checked = (value >= 0);
		if (ccwBox) ccwBox.checked = (value < 0);
	});
}

function normalizeAxisChoice(value, fallbackAxis) {
	const fallback = MODEL_AXIS_CHOICES.includes(fallbackAxis) ? fallbackAxis : "x";
	if (typeof value === "number" && Number.isInteger(value)) {
		return MODEL_AXIS_FROM_CODE.hasOwnProperty(value) ? MODEL_AXIS_FROM_CODE[value] : fallback;
	}
	if (typeof value === "string") {
		const trimmed = value.trim().toLowerCase();
		if (MODEL_AXIS_CHOICES.includes(trimmed)) {
			return trimmed;
		}
		const parsed = parseInt(trimmed, 10);
		if (!Number.isNaN(parsed) && MODEL_AXIS_FROM_CODE.hasOwnProperty(parsed)) {
			return MODEL_AXIS_FROM_CODE[parsed];
		}
	}
	return fallback;
}

function markAxisSelectConflicts(conflicts) {
	const conflictSet = conflicts instanceof Set ? conflicts : new Set();
	MODEL_AXIS_CHOICES.forEach(axis => {
		const selectId = MODEL_AXIS_MAP_IDS[axis];
		const select = selectId ? document.getElementById(selectId) : null;
		if (!select) return;
		if (conflictSet.has(axis)) {
			select.style.outline = "2px solid #ff6b6b";
			select.style.backgroundColor = "rgba(255, 107, 107, 0.12)";
		} else {
			select.style.outline = "";
			select.style.backgroundColor = "";
		}
	});
}

function paintModelAxisSelects() {
	window.cachedModelAxisMap = window.cachedModelAxisMap || { x: "x", y: "y", z: "z" };
	MODEL_AXIS_CHOICES.forEach(axis => {
		const selectId = MODEL_AXIS_MAP_IDS[axis];
		const select = selectId ? document.getElementById(selectId) : null;
		if (!select) return;
		const choice = normalizeAxisChoice(window.cachedModelAxisMap[axis], axis);
		if (select.value !== choice) {
			select.value = choice;
		}
	});
	validateModelAxisMapping();
}

function validateModelAxisMapping(options = {}) {
	const warn = !!options.warn;
	window.cachedModelAxisMap = window.cachedModelAxisMap || { x: "x", y: "y", z: "z" };
	const seen = new Map();
	const conflicts = new Set();

	MODEL_AXIS_CHOICES.forEach(axis => {
		const choice = normalizeAxisChoice(window.cachedModelAxisMap[axis], axis);
		window.cachedModelAxisMap[axis] = choice;
		if (seen.has(choice)) {
			conflicts.add(axis);
			conflicts.add(seen.get(choice));
		} else {
			seen.set(choice, axis);
		}
	});

	markAxisSelectConflicts(conflicts);

	if (conflicts.size && warn) {
		const label = { x: "X", y: "Y", z: "Z" };
		const summary = Array.from(conflicts).map(a => label[a] || a.toUpperCase()).join(", ");
		alert(`Each 3D model axis must map to a unique sensor axis.\nConflicting selections: ${summary}.`);
	}
	return conflicts.size === 0;
}

function setModelAxisMapping(axis, value, options = {}) {
	const normalizedAxis = MODEL_AXIS_CHOICES.includes(axis) ? axis : "x";
	const choice = normalizeAxisChoice(value, normalizedAxis);
	window.cachedModelAxisMap = window.cachedModelAxisMap || { x: "x", y: "y", z: "z" };
	window.cachedModelAxisMap[normalizedAxis] = choice;

	if (options.updateSelect !== false) {
		const selectId = MODEL_AXIS_MAP_IDS[normalizedAxis];
		const select = selectId ? document.getElementById(selectId) : null;
		if (select) {
			select.value = choice;
		}
	}

	if (!options.skipValidation) {
		validateModelAxisMapping();
	}

	if (!options.skipApply) {
		if (typeof window.applyModelOrientationOffsets === "function") {
			window.applyModelOrientationOffsets();
		}
		if (typeof window.update3DOrientation === "function") {
			const roll = (typeof window.rollDeg === "number") ? window.rollDeg : 0;
			const pitch = (typeof window.pitchDeg === "number") ? window.pitchDeg : 0;
			const heading = (typeof window.headingDeg === "number") ? window.headingDeg : 0;
			window.update3DOrientation(roll, pitch, heading);
		}
	}

	return choice;
}

window.paintModelDirectionControls = paintModelDirectionControls;
window.setModelDirectionValue = setModelDirectionValue;
window.paintModelAxisSelects = paintModelAxisSelects;
window.validateModelAxisMapping = validateModelAxisMapping;
window.setModelAxisMapping = setModelAxisMapping;

