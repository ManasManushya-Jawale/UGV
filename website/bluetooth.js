const SERVICE_UUID = "67676767-6767-6767-6767-676767676767";
const SENSOR_CHARACTERISTIC_UUID = "67676767-6767-6767-6767-676767676768";
const CAR_CHARACTERISTIC_UUID = "67676767-6767-6767-6767-676767676769";

const encoder = new TextEncoder();
const decoder = new TextDecoder();

let device = null;
let server = null;
let service = null;
let carCharacteristic = null;
let sensorCharacteristic = null;
let onDataCallback = null;
let onDisconnectCallback = null;

export let jsonText = {
  t: 0,
  angle: 0,
  distance: 0,
  temperature: 0,
  humidity: 0,
  pressure: 0,
  mpu_ok: 0,
  ax: 0,
  ay: 0,
  az: 0,
  gx: 0,
  gy: 0,
  gz: 0,
};

export let connected = false;

function handleDisconnected() {
  const wasConnected = connected;
  connected = false;
  server = null;
  service = null;
  carCharacteristic = null;
  sensorCharacteristic = null;
  if (wasConnected && typeof onDisconnectCallback === "function") {
    onDisconnectCallback();
  }
}

function handleSensorNotification(event) {
  const data = event.target.value;
  if (!data) return;
  const message = decoder.decode(data);
  try {
    const parsed = JSON.parse(message);
    if (parsed && typeof parsed === "object") {
      jsonText = parsed;
      if (typeof onDataCallback === "function") {
        onDataCallback(parsed);
      }
    }
  } catch {
    // Ignore malformed or truncated BLE notification packets
  }
}

export async function connectBLE({ onData, onDisconnect } = {}) {
  console.log({
    browser: navigator.userAgent,
    secure: window.isSecureContext,
    bluetoothExists: "bluetooth" in navigator,
    bluetooth: navigator.bluetooth
  });
  onDataCallback = onData || null;
  onDisconnectCallback = onDisconnect || null;

  const selectedDevice = await navigator.bluetooth.requestDevice({
    acceptAllDevices: true,
    optionalServices: [SERVICE_UUID]
  });

  if (device && device !== selectedDevice) {
    device.removeEventListener("gattserverdisconnected", handleDisconnected);
  }
  device = selectedDevice;
  device.removeEventListener("gattserverdisconnected", handleDisconnected);
  device.addEventListener("gattserverdisconnected", handleDisconnected);

  server = await device.gatt.connect();
  service = await server.getPrimaryService(SERVICE_UUID);
  sensorCharacteristic = await service.getCharacteristic(SENSOR_CHARACTERISTIC_UUID);
  carCharacteristic = await service.getCharacteristic(CAR_CHARACTERISTIC_UUID);

  connected = true;
  await startSensorUpdates();
}

export function disconnectBLE() {
  onDisconnectCallback = null;
  if (sensorCharacteristic) {
    sensorCharacteristic.removeEventListener("characteristicvaluechanged", handleSensorNotification);
  }
  if (device && device.gatt && device.gatt.connected) {
    device.gatt.disconnect();
  }
  handleDisconnected();
}

export async function sendCommand(command) {
  if (!connected || !carCharacteristic || !command) return;
  await carCharacteristic.writeValue(encoder.encode(command));
}

async function startSensorUpdates() {
  sensorCharacteristic.removeEventListener("characteristicvaluechanged", handleSensorNotification);
  sensorCharacteristic.addEventListener("characteristicvaluechanged", handleSensorNotification);
  await sensorCharacteristic.startNotifications();
}
