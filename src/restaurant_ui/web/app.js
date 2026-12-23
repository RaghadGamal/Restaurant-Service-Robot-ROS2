'use strict';

// The restaurant room in metres, same as the Gazebo world (x to the right, y up).
const ROOM = { xMin: -3, xMax: 13, yMin: -7, yMax: 7 };
const POLL_MS = 500;   // ask the server for the robot's state twice a second

const els = {
  mascot: document.getElementById('mascot'),
  title: document.getElementById('status-title'),
  detail: document.getElementById('status-detail'),
  floor: document.getElementById('floor'),
  robot: document.getElementById('robot'),
  heading: document.getElementById('robot-heading'),
  note: document.getElementById('floor-note'),
  dialog: document.getElementById('confirm'),
  dialogTitle: document.getElementById('confirm-title'),
  dialogText: document.getElementById('confirm-text'),
  dialogSend: document.getElementById('confirm-send'),
  toast: document.getElementById('toast'),
};

const tableButtons = new Map();   // table number -> button
let chosenTable = null;
let toastTimer = null;

// metres -> position on the map, in percent
function toPercent(x, y) {
  return {
    left: ((x - ROOM.xMin) / (ROOM.xMax - ROOM.xMin)) * 100,
    top: ((ROOM.yMax - y) / (ROOM.yMax - ROOM.yMin)) * 100,
  };
}

function drawTables(tables) {
  for (const t of tables) {
    const pos = toPercent(t.x, t.y);
    const button = document.createElement('button');
    button.className = 'table';
    button.type = 'button';
    button.style.left = pos.left + '%';
    button.style.top = pos.top + '%';
    button.setAttribute('aria-label', `Table ${t.number}`);
    button.innerHTML =
      '<span class="chairs"><span class="chair"></span><span class="chair"></span></span>' +
      `<span class="tabletop" aria-hidden="true">${t.number}</span>` +
      '<span class="chairs"><span class="chair"></span><span class="chair"></span></span>';
    button.addEventListener('click', () => openConfirm(t.number));
    els.floor.insertBefore(button, els.robot);
    tableButtons.set(t.number, button);
  }
}

// What to show for the robot's state. state is null when the server can't be reached.
function describe(state) {
  if (!state) {
    return { title: "Can't reach the order server",
             detail: 'Check that order_ui is running, then reload this page.',
             mood: 'offline', table: null, active: false };
  }
  if (!state.manager) {
    return { title: 'Delivery manager not running',
             detail: "Orders are sent, but Lucy won't move until the delivery manager starts.",
             mood: 'offline', table: state.lastOrder, active: false };
  }
  const [word, number] = (state.status || '').split(' ');
  const n = Number(number);
  switch (word) {
    case 'IDLE':
      return { title: 'Ready in the kitchen', detail: 'Tap a table to send her an order.',
               mood: 'idle', table: null, active: false };
    case 'GOING_TO_TABLE':
      return { title: `On her way to table ${n}`, detail: 'Carrying the order from the kitchen.',
               mood: 'moving', table: n, active: true };
    case 'AT_TABLE':
      return { title: `Serving table ${n}`, detail: 'Take your order from her tray.',
               mood: 'serving', table: n, active: true };
    case 'RETURNING':
      return { title: 'Heading back to the kitchen', detail: "She'll be ready for the next order soon.",
               mood: 'moving', table: null, active: false };
    default:
      return { title: state.status || 'Waiting for her first update',
               detail: 'Tap a table to send her an order.', mood: 'idle', table: null, active: false };
  }
}

function render(state) {
  if (state && tableButtons.size === 0) drawTables(state.tables);

  const view = describe(state);
  // only touch the text when it changes, so screen readers don't repeat it
  if (els.title.textContent !== view.title) els.title.textContent = view.title;
  if (els.detail.textContent !== view.detail) els.detail.textContent = view.detail;
  els.mascot.dataset.mood = view.mood;

  for (const [number, button] of tableButtons) {
    button.classList.toggle('is-target', number === view.table);
    button.classList.toggle('is-active', number === view.table && view.active);
  }

  const robot = state && state.robot;
  els.robot.hidden = !robot;
  els.note.hidden = Boolean(robot) || !state;
  if (robot) {
    const pos = toPercent(robot.x, robot.y);
    els.robot.style.left = pos.left + '%';
    els.robot.style.top = pos.top + '%';
    // yaw turns counter-clockwise; on screen (y down) that is a negative CSS rotation
    els.heading.style.transform = `rotate(${-robot.yaw}rad)`;
  }
}

async function poll() {
  try {
    const res = await fetch('/api/state', { cache: 'no-store' });
    render(res.ok ? await res.json() : null);
  } catch (err) {
    render(null);
  }
  setTimeout(poll, POLL_MS);
}

function openConfirm(number) {
  chosenTable = number;
  els.dialogTitle.textContent = `Table ${number}`;
  els.dialogText.textContent = `Lucy will bring the order from the kitchen to table ${number}.`;
  els.dialogSend.textContent = `Send to table ${number}`;
  els.dialog.returnValue = '';
  els.dialog.showModal();
}

els.dialog.addEventListener('close', () => {
  if (els.dialog.returnValue === 'send') sendOrder(chosenTable);
});

async function sendOrder(number) {
  try {
    const res = await fetch('/api/order', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ table: number }),
    });
    const reply = await res.json();
    if (!reply.ok) {
      showToast(reply.error);
    } else if (reply.listeners === 0) {
      showToast(`Order sent to table ${number}. The delivery manager isn't running, so Lucy won't move.`);
    } else {
      showToast(`Order sent to table ${number}`);
    }
  } catch (err) {
    showToast("Couldn't send the order. Check that order_ui is running.");
  }
}

function showToast(text) {
  els.toast.textContent = text;
  els.toast.classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => els.toast.classList.remove('show'), 4000);
}

poll();
