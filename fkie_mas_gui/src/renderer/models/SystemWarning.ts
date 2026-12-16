/**
 * SystemWarning models a warning from system nodes on ROS side.
 */
export default class SystemWarning {
  /**
   * Short warning message.
   */
  message: string;

  /**
   * Long description.
   */
  details: string;

  /**
   * Note on the possible solution.
   */
  hint: string | undefined;

  timestamp?: number;

  constructor(msg: string, details: string, hint: string) {
    this.message = msg;
    this.details = details;
    this.hint = hint;
  }
}
