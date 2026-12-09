export type TLifecycleTransition = { label: string; id: number };
/**
 * Lifecycle state of a node.
 */
export default class LifecycleState {
  /**
   * Unique identifier
   */
  id: string;

  /**
   * ROS name (including namespace)
   */
  name: string;

  state: string;

  available_transitions: TLifecycleTransition[] = [];

  constructor(id: string, name: string, state: string, available_transitions: TLifecycleTransition[]) {
    this.id = id;
    this.name = name;
    this.state = state;
    this.available_transitions = available_transitions;
  }
}

export const GroupLifecycleStatus = {
  NOT_CONFIGURED: 0,
  INACTIVE: 1,
  ACTIVE: 2,
  FINALIZED: 3,
  NO_ONE: 10,
};
