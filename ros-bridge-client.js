/**
 * Simulacra Twin v0.6.1 — Public Deployment Build (External ROS 2 & Gazebo Fleet Control Disabled)
 * Browser-based standalone simulation only. Private Gazebo Harmonic physics fleet validation
 * and ROS 2 Jazzy control endpoints are intentionally excluded from public website builds.
 * twin.html also enforces Content-Security-Policy connect-src 'none'.
 */
export const ROS_BRIDGE_PROTOCOL_VERSION = '0.6.1-public-disabled';
export const DEFAULT_BRIDGE_URL = '';
export function isLoopbackWsUrl() { return false; }
export class RosBridgeClient {
  constructor() {
    this.status = 'disabled';
    this.gazeboFleetActive = false;
  }
  connect() {
    throw new Error('External ROS 2 / Gazebo Fleet control is disabled in the public standalone build.');
  }
  disconnect() {}
  sendFleetCommand() { return false; }
  tickWatchdogs() {}
  getStatusSnapshot() {
    return {
      status: 'disabled',
      estopActive: false,
      controlMode: 'internal',
      gazeboFleetActive: false,
      gazeboTelemetryState: 'unavailable',
    };
  }
}
