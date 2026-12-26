/**
 * Lightweight WebSocket client for ROS 2 `rosbridge_server` (`rosbridge_suite`).
 * Zero external ROS dependencies — speaks native rosbridge JSON v2 protocol.
 *
 * Subscribes:
 *   - /joint_states        (sensor_msgs/msg/JointState)
 *   - /antdroid/battery    (sensor_msgs/msg/BatteryState or std_msgs/msg/Float32)
 *   - /imu/data            (sensor_msgs/msg/Imu)
 *
 * Publishes (exact `antdroid_msgs` contracts):
 *   - /cmd_vel             (geometry_msgs/msg/Twist)
 *   - /antdroid/gait       (antdroid_msgs/msg/Gait)
 *   - /antdroid/balance    (antdroid_msgs/msg/Balance)
 *   - /antdroid/pose_cmd   (antdroid_msgs/msg/PoseCommand)
 *
 * Calls services:
 *   - /antdroid/set_servo_power      (antdroid_msgs/srv/SetServoPower)
 *   - /antdroid/calibration_control  (antdroid_msgs/srv/CalibrationControl)
 */

import { LEG_NAMES, radToDeg, type GaitType, type JointAnglesDeg, type PoseType } from '../kinematics/constants';

export type RosConnectionStatus = 'disconnected' | 'connecting' | 'connected' | 'error';

export interface RosTelemetry {
  batteryVoltage: number | null;
  imuRollDeg: number | null;
  imuPitchDeg: number | null;
  imuYawDeg: number | null;
  jointStates: JointAnglesDeg[] | null;
  lastMessageAgeMs: number | null;
}

export interface RosbridgeCallbacks {
  onStatus?: (status: RosConnectionStatus, message?: string) => void;
  onTelemetry?: (telemetry: RosTelemetry) => void;
}

interface RosbridgeMessage {
  op: string;
  topic?: string;
  service?: string;
  id?: string;
  msg?: Record<string, unknown>;
  values?: Record<string, unknown>;
  result?: boolean;
}

function quatToEulerDeg(x: number, y: number, z: number, w: number) {
  const sinr = 2 * (w * x + y * z);
  const cosr = 1 - 2 * (x * x + y * y);
  const roll = Math.atan2(sinr, cosr);

  const sinp = 2 * (w * y - z * x);
  const pitch = Math.abs(sinp) >= 1 ? Math.sign(sinp) * (Math.PI / 2) : Math.asin(sinp);

  const siny = 2 * (w * z + x * y);
  const cosy = 1 - 2 * (y * y + z * z);
  const yaw = Math.atan2(siny, cosy);

  return {
    rollDeg: radToDeg(roll),
    pitchDeg: radToDeg(pitch),
    yawDeg: radToDeg(yaw),
  };
}

export class RosbridgeClient {
  private ws: WebSocket | null = null;
  private status: RosConnectionStatus = 'disconnected';
  private callbacks: RosbridgeCallbacks;
  private callCounter = 0;
  private pendingServices = new Map<string, (res: RosbridgeMessage) => void>();
  private lastRxTime = 0;
  private advertised = new Set<string>();

  public telemetry: RosTelemetry = {
    batteryVoltage: null,
    imuRollDeg: null,
    imuPitchDeg: null,
    imuYawDeg: null,
    jointStates: null,
    lastMessageAgeMs: null,
  };

  constructor(callbacks: RosbridgeCallbacks = {}) {
    this.callbacks = callbacks;
  }

  public getStatus(): RosConnectionStatus {
    return this.status;
  }

  public isConnected(): boolean {
    return this.status === 'connected' && this.ws?.readyState === WebSocket.OPEN;
  }

  public connect(url: string): void {
    this.disconnect();
    this.setStatus('connecting', `Conectando a ${url}...`);

    try {
      const ws = new WebSocket(url);
      this.ws = ws;

      ws.onopen = () => {
        this.advertised.clear();
        this.setStatus('connected', 'Conectado a rosbridge');
        this.subscribe('/joint_states', 'sensor_msgs/msg/JointState');
        this.subscribe('/antdroid/battery', 'sensor_msgs/msg/BatteryState');
        this.subscribe('/imu/data', 'sensor_msgs/msg/Imu');
        this.advertise('/cmd_vel', 'geometry_msgs/msg/Twist');
        this.advertise('/antdroid/gait', 'antdroid_msgs/msg/Gait');
        this.advertise('/antdroid/balance', 'antdroid_msgs/msg/Balance');
        this.advertise('/antdroid/pose_cmd', 'antdroid_msgs/msg/PoseCommand');
      };

      ws.onmessage = (ev) => {
        try {
          const data = JSON.parse(String(ev.data)) as RosbridgeMessage;
          this.handleMessage(data);
        } catch {
          // Ignore malformed packet
        }
      };

      ws.onerror = () => {
        this.setStatus('error', 'Error de conexión WebSocket');
      };

      ws.onclose = () => {
        if (this.ws === ws) {
          this.ws = null;
          this.pendingServices.clear();
          if (this.status !== 'error') {
            this.setStatus('disconnected', 'Desconectado');
          }
        }
      };
    } catch (err) {
      this.setStatus('error', `URL inválida: ${String(err)}`);
    }
  }

  public disconnect(): void {
    if (this.ws) {
      const old = this.ws;
      this.ws = null;
      old.close();
    }
    this.pendingServices.clear();
    this.advertised.clear();
    this.setStatus('disconnected', 'Desconectado');
  }

  private setStatus(status: RosConnectionStatus, message?: string): void {
    this.status = status;
    this.callbacks.onStatus?.(status, message);
  }

  private send(payload: Record<string, unknown>): void {
    if (this.ws?.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(payload));
    }
  }

  private subscribe(topic: string, type: string): void {
    this.send({ op: 'subscribe', topic, type });
  }

  private advertise(topic: string, type: string): void {
    if (this.advertised.has(topic)) return;
    this.advertised.add(topic);
    this.send({ op: 'advertise', topic, type });
  }

  private handleMessage(data: RosbridgeMessage): void {
    this.lastRxTime = performance.now();

    if (data.op === 'service_response' && data.id) {
      const cb = this.pendingServices.get(data.id);
      if (cb) {
        this.pendingServices.delete(data.id);
        cb(data);
      }
      return;
    }

    if (data.op !== 'publish' || !data.topic || !data.msg) return;

    if (data.topic === '/antdroid/battery') {
      const val = Number(data.msg.voltage ?? data.msg.data);
      if (Number.isFinite(val)) {
        this.telemetry.batteryVoltage = val;
      }
    } else if (data.topic === '/imu/data') {
      const q = data.msg.orientation as
        | { x: number; y: number; z: number; w: number }
        | undefined;
      if (q) {
        const e = quatToEulerDeg(q.x ?? 0, q.y ?? 0, q.z ?? 0, q.w ?? 1);
        this.telemetry.imuRollDeg = e.rollDeg;
        this.telemetry.imuPitchDeg = e.pitchDeg;
        this.telemetry.imuYawDeg = e.yawDeg;
      }
    } else if (data.topic === '/joint_states') {
      const names = data.msg.name as string[] | undefined;
      const positions = data.msg.position as number[] | undefined;
      if (Array.isArray(names) && Array.isArray(positions)) {
        const next: JointAnglesDeg[] = Array.from({ length: 6 }, () => ({
          coxa: 0,
          femur: 0,
          tibia: 0,
        }));
        for (let k = 0; k < names.length; k++) {
          const n = names[k].toUpperCase();
          const rad = positions[k] ?? 0;
          const urdfDeg = radToDeg(rad);
          for (let i = 0; i < 6; i++) {
            const legTag = LEG_NAMES[i];
            if (n.includes(legTag) || n.includes(`LEG_${i}`)) {
              const isLeft = i % 2 === 0;
              // Convert canonical URDF right-handed angles -> leg.cpp signed angles
              if (n.includes('COXA')) next[i].coxa = -urdfDeg;
              else if (n.includes('FEMUR')) next[i].femur = isLeft ? -urdfDeg : urdfDeg;
              else if (n.includes('TIBIA')) next[i].tibia = isLeft ? -urdfDeg : urdfDeg;
            }
          }
        }
        this.telemetry.jointStates = next;
      }
    }

    this.telemetry.lastMessageAgeMs = 0;
    this.callbacks.onTelemetry?.({ ...this.telemetry });
  }

  public getLastMessageAgeMs(): number | null {
    if (this.lastRxTime === 0) return null;
    return Math.round(performance.now() - this.lastRxTime);
  }

  public publishCmdVel(vxMps: number, vyMps: number, wzRadS: number): void {
    if (!this.isConnected()) return;
    this.send({
      op: 'publish',
      topic: '/cmd_vel',
      msg: {
        linear: { x: vxMps, y: vyMps, z: 0 },
        angular: { x: 0, y: 0, z: wzRadS },
      },
    });
  }

  public publishGait(
    gait: GaitType,
    sequence: readonly number[] = [0, 1, 1, 0, 0, 1],
    stepHeightMm = 30,
    footDistanceMm = 120,
    bodyHeightMm = 110,
  ): void {
    if (!this.isConnected()) return;
    const gaitMap: Record<GaitType, number> = {
      custom: 0,
      tripod: 1,
      ripple: 2,
      wave: 3,
    };
    this.send({
      op: 'publish',
      topic: '/antdroid/gait',
      msg: {
        gait_type: gaitMap[gait],
        sequence: Array.from(sequence.slice(0, 6)),
        step_height_mm: stepHeightMm,
        foot_distance_mm: footDistanceMm,
        body_height_mm: Math.abs(bodyHeightMm),
      },
    });
  }

  public publishBalance(rollDeg: number, pitchDeg: number, yawDeg: number): void {
    if (!this.isConnected()) return;
    this.send({
      op: 'publish',
      topic: '/antdroid/balance',
      msg: {
        pitch_deg: pitchDeg,
        roll_deg: rollDeg,
        yaw_deg: yawDeg,
        offset_x_mm: 0,
        offset_y_mm: 0,
        offset_z_mm: 0,
      },
    });
  }

  public publishPose(pose: PoseType): void {
    if (!this.isConnected()) return;
    const poseMap: Record<PoseType, number> = {
      stand: 0,
      attack: 4,
      say_hello: 5,
      calibration_zero: 6,
    };
    this.send({
      op: 'publish',
      topic: '/antdroid/pose_cmd',
      msg: { pose: poseMap[pose] },
    });
  }

  public callService(
    service: string,
    args: Record<string, unknown>,
  ): Promise<RosbridgeMessage> {
    return new Promise((resolve, reject) => {
      if (!this.isConnected()) {
        reject(new Error('No conectado a rosbridge'));
        return;
      }
      const id = `svc_${++this.callCounter}`;
      this.pendingServices.set(id, resolve);
      this.send({ op: 'call_service', service, args, id });
      window.setTimeout(() => {
        if (this.pendingServices.has(id)) {
          this.pendingServices.delete(id);
          reject(new Error(`Timeout llamando a ${service}`));
        }
      }, 4000);
    });
  }

  public setServoPower(enabled: boolean): Promise<RosbridgeMessage> {
    return this.callService('/antdroid/set_servo_power', { enable: enabled });
  }

  public triggerCalibration(
    command = 3, // CMD_GO_ZERO
    leg = 0,
    joint = 0,
    angleDeg = 90,
    moveToAngle = true,
  ): Promise<RosbridgeMessage> {
    return this.callService('/antdroid/calibration_control', {
      command,
      leg,
      joint,
      angle_deg: angleDeg,
      move_to_angle: moveToAngle,
    });
  }

  /** Build default MJPEG preview URL matching `web_video_server` on RPi 4. */
  public static buildMjpegUrl(wsUrl: string): string {
    try {
      const parsed = new URL(wsUrl);
      const host = parsed.hostname || 'localhost';
      return `http://${host}:8080/stream?topic=/camera/image_raw`;
    } catch {
      return 'http://localhost:8080/stream?topic=/camera/image_raw';
    }
  }
}
