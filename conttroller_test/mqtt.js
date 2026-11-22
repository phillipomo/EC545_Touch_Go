const mqtt = require('mqtt');
const BROKER_URL = 'mqtt://rasticvm.internal';
const TOPIC = 'rb/#';               

const client = mqtt.connect(BROKER_URL, {
  clientId: 'phillipo',
});

client.on('connect', () => {
  console.log(`Connected to MQTT broker: ${BROKER_URL}`);
  client.subscribe(TOPIC, (err) => {
    if (err) {
      console.error('Subscribe error:', err);
    } else {
      console.log(`Subscribed to topic: ${TOPIC}`);
    }
  });
});

client.on('message', (topic, message) => {
  console.log(`[${topic}] ${message.toString()}`);
});

client.on('error', (err) => {
  console.error('MQTT error:', err);
});

client.on('close', () => {
  console.log('Connection closed');
});