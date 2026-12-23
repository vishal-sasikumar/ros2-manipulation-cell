// A small client for rosbridge, which sends ROS messages as JSON over a WebSocket.

export class Ros {
  constructor(url, onConnectionChange) {
    this.url = url;
    this.onConnectionChange = onConnectionChange;
    this.subscriptions = [];
    this.pending = new Map(); // service calls that wait for an answer
    this.nextId = 1;
    this.connect();
  }

  connect() {
    this.socket = new WebSocket(this.url);
    this.socket.onopen = () => {
      this.subscriptions.forEach((s) => this.sendSubscription(s));
      this.onConnectionChange(true);
    };
    this.socket.onmessage = (event) => this.receive(JSON.parse(event.data));
    this.socket.onclose = () => {
      this.pending.forEach(({ reject }) => reject(new Error('Connection lost')));
      this.pending.clear();
      this.onConnectionChange(false);
      setTimeout(() => this.connect(), 2000); // Keep trying to reconnect.
    };
  }

  /** Wait at least minInterval ms between messages. Newer ones replace older ones. */
  subscribe(topic, type, callback, minInterval = 0) {
    const subscription = { topic, type, callback, minInterval };
    this.subscriptions.push(subscription);
    if (this.socket.readyState === WebSocket.OPEN) this.sendSubscription(subscription);
  }

  sendSubscription({ topic, type, minInterval }) {
    const limit = minInterval ? { throttle_rate: minInterval, queue_length: 1 } : {};
    this.send({ op: 'subscribe', topic, type, ...limit });
  }

  callService(service, type) {
    return new Promise((resolve, reject) => {
      if (this.socket.readyState !== WebSocket.OPEN) {
        reject(new Error('Not connected'));
        return;
      }
      const id = `call_${this.nextId++}`;
      this.pending.set(id, { resolve, reject });
      this.send({ op: 'call_service', id, service, type, args: {} });
    });
  }

  send(message) {
    this.socket.send(JSON.stringify(message));
  }

  receive(message) {
    if (message.op === 'publish') {
      this.subscriptions
        .filter((s) => s.topic === message.topic)
        .forEach((s) => s.callback(message.msg));
    } else if (message.op === 'service_response') {
      const call = this.pending.get(message.id);
      this.pending.delete(message.id);
      if (!call) return;
      if (message.result) call.resolve(message.values);
      else call.reject(new Error(String(message.values)));
    }
  }
}
