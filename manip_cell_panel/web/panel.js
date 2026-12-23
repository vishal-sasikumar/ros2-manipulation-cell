import { Ros } from './ros.js';

const STATES = ['Idle', 'Running', 'Homing', 'Stopped']; // CellStatus.msg
const HEARTBEAT_TIMEOUT = 3000; // milliseconds
const NODE = 'pick_place_node: ';
const $ = (id) => document.getElementById(id);

let connected = false;
let status = null; // latest CellStatus
let statusTime = 0;
let lastBeat = null;
let lastBeatTime = 0;
let nodeReady = false;

const ros = new Ros(`ws://${location.hostname}:9090`, (isConnected) => {
  connected = isConnected;
  render();
});

ros.subscribe('/cell/status', 'manip_cell_interfaces/msg/CellStatus', (message) => {
  status = message;
  statusTime = Date.now();
  render();
});

// Never limit the rate of this topic. Several nodes report on it at the same moment,
// and a limit would drop our heartbeat.
ros.subscribe('/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray', (message) => {
  for (const item of message.status) {
    if (!item.name.startsWith(NODE)) continue; // Other nodes report here too.
    const values = Object.fromEntries(item.values.map((v) => [v.key, v.value]));
    if (item.name === `${NODE}Heartbeat`) {
      if (values.Beats !== lastBeat) lastBeatTime = Date.now();
      lastBeat = values.Beats;
      nodeReady = values.State === 'active';
    } else if (item.name === `${NODE}Goals`) {
      showRows('goals', Object.entries(values));
    } else if (item.name === `${NODE}Joint limits`) {
      showMargins(item.message, values);
    }
  }
  render();
});

ros.subscribe('/joint_states', 'sensor_msgs/msg/JointState', (message) => {
  message.name.forEach((name, i) => {
    const cell = document.querySelector(`[data-position="${name}"]`);
    if (cell) cell.textContent = `${((message.position[i] * 180) / Math.PI).toFixed(1)}°`;
  });
}, 100); // Ten times per second is enough for a person to read.

function showRows(id, entries) {
  $(id).replaceChildren(...entries.map(([label, value]) => makeRow(label, value)));
}

function makeRow(...texts) {
  const row = document.createElement('tr');
  for (const text of texts) row.insertCell().textContent = text;
  return row;
}

function showMargins(message, values) {
  $('joint-message').textContent = message;
  const margins = Object.entries(values).filter(([key]) => key.endsWith('margin (rad)'));
  for (const [key, value] of margins) {
    const joint = key.split(' ')[0];
    let row = $(joint);
    if (!row) {
      row = makeRow(joint.replace('panda_joint', 'Joint '), '–', '');
      row.id = joint;
      row.cells[1].dataset.position = joint;
      $('joints').append(row);
    }
    const degrees = (Number(value) * 180) / Math.PI;
    row.cells[2].textContent = `${degrees.toFixed(1)}°`;
  }
}

/** Return a problem that makes the cell unusable, or null. */
function findProblem() {
  if (!connected) return 'Not connected to the robot';
  // A crashed node cannot report its own crash, so silence counts as an error.
  if (Date.now() - lastBeatTime > HEARTBEAT_TIMEOUT) return 'No heartbeat from the robot';
  if (Date.now() - statusTime > HEARTBEAT_TIMEOUT) return 'The task manager is not responding';
  if (!nodeReady) return 'The robot is not ready';
  return null;
}

function render() {
  const problem = findProblem();
  const moving = status !== null && (status.state === 1 || status.state === 2);

  $('health').textContent = problem ?? 'Robot connected';
  $('health').className = problem ? 'bad' : 'good';
  $('state').textContent = problem || !status ? 'Unknown' : STATES[status.state];
  $('message').textContent = problem || !status ? '' : status.message;
  $('part-warning').hidden = !status?.may_hold_part;
  $('cycle').textContent = status?.cycles ? `${status.cycle} of ${status.cycles}` : '–';
  $('part').textContent = status?.object_id || '–';
  $('phase').textContent = status?.phase || '–';
  $('succeeded').textContent = status?.cycles ? status.succeeded : '–';

  $('start').disabled = Boolean(problem) || moving;
  $('home').disabled = Boolean(problem) || moving;
  // Cancel stays available whenever a request could still get through.
  $('cancel').disabled = !connected;
}

async function press(name) {
  try {
    const answer = await ros.callService(`/cell/${name}`, 'std_srvs/srv/Trigger');
    $('answer').textContent = `${name}: ${answer.message}`;
  } catch (error) {
    $('answer').textContent = `${name} failed: ${error.message}`;
  }
}

$('start').onclick = () => {
  const question = 'The gripper may hold a part. Starting opens it, and the part will fall. Start?';
  if (!status?.may_hold_part || confirm(question)) press('start');
};
$('home').onclick = () => press('home');
$('cancel').onclick = () => press('cancel');

setInterval(render, 500); // Notice silence even when no message arrives.
render();
