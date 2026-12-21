// Alberti opens on the 3D model. Upstream's tests describe a panel that starts closed and empty,
// so the test setup turns this off and those tests stay as upstream wrote them.
let startsOnModel = true;

export const rightPanelStartsOnModel = (): boolean => startsOnModel;

export function __setRightPanelStartsOnModelForTests(value: boolean): void {
  startsOnModel = value;
}
