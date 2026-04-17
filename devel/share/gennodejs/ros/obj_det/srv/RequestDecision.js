// Auto-generated. Do not edit!

// (in-package obj_det.srv)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;
let geometry_msgs = _finder('geometry_msgs');

//-----------------------------------------------------------


//-----------------------------------------------------------

class RequestDecisionRequest {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.best_pose = null;
      this.target_position = null;
    }
    else {
      if (initObj.hasOwnProperty('best_pose')) {
        this.best_pose = initObj.best_pose
      }
      else {
        this.best_pose = new geometry_msgs.msg.PoseStamped();
      }
      if (initObj.hasOwnProperty('target_position')) {
        this.target_position = initObj.target_position
      }
      else {
        this.target_position = new geometry_msgs.msg.PoseStamped();
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type RequestDecisionRequest
    // Serialize message field [best_pose]
    bufferOffset = geometry_msgs.msg.PoseStamped.serialize(obj.best_pose, buffer, bufferOffset);
    // Serialize message field [target_position]
    bufferOffset = geometry_msgs.msg.PoseStamped.serialize(obj.target_position, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type RequestDecisionRequest
    let len;
    let data = new RequestDecisionRequest(null);
    // Deserialize message field [best_pose]
    data.best_pose = geometry_msgs.msg.PoseStamped.deserialize(buffer, bufferOffset);
    // Deserialize message field [target_position]
    data.target_position = geometry_msgs.msg.PoseStamped.deserialize(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += geometry_msgs.msg.PoseStamped.getMessageSize(object.best_pose);
    length += geometry_msgs.msg.PoseStamped.getMessageSize(object.target_position);
    return length;
  }

  static datatype() {
    // Returns string type for a service object
    return 'obj_det/RequestDecisionRequest';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'e426d8a0b57d9f4d43ef40900e6fa7e6';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Request: 最佳观测位姿 + 目标物体质心位置
    geometry_msgs/PoseStamped best_pose
    geometry_msgs/PoseStamped target_position
    
    
    ================================================================================
    MSG: geometry_msgs/PoseStamped
    # A Pose with reference coordinate frame and timestamp
    Header header
    Pose pose
    
    ================================================================================
    MSG: std_msgs/Header
    # Standard metadata for higher-level stamped data types.
    # This is generally used to communicate timestamped data 
    # in a particular coordinate frame.
    # 
    # sequence ID: consecutively increasing ID 
    uint32 seq
    #Two-integer timestamp that is expressed as:
    # * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
    # * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
    # time-handling sugar is provided by the client library
    time stamp
    #Frame this data is associated with
    string frame_id
    
    ================================================================================
    MSG: geometry_msgs/Pose
    # A representation of pose in free space, composed of position and orientation. 
    Point position
    Quaternion orientation
    
    ================================================================================
    MSG: geometry_msgs/Point
    # This contains the position of a point in free space
    float64 x
    float64 y
    float64 z
    
    ================================================================================
    MSG: geometry_msgs/Quaternion
    # This represents an orientation in free space in quaternion form.
    
    float64 x
    float64 y
    float64 z
    float64 w
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new RequestDecisionRequest(null);
    if (msg.best_pose !== undefined) {
      resolved.best_pose = geometry_msgs.msg.PoseStamped.Resolve(msg.best_pose)
    }
    else {
      resolved.best_pose = new geometry_msgs.msg.PoseStamped()
    }

    if (msg.target_position !== undefined) {
      resolved.target_position = geometry_msgs.msg.PoseStamped.Resolve(msg.target_position)
    }
    else {
      resolved.target_position = new geometry_msgs.msg.PoseStamped()
    }

    return resolved;
    }
};

class RequestDecisionResponse {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.decision = null;
    }
    else {
      if (initObj.hasOwnProperty('decision')) {
        this.decision = initObj.decision
      }
      else {
        this.decision = 0;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type RequestDecisionResponse
    // Serialize message field [decision]
    bufferOffset = _serializer.uint8(obj.decision, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type RequestDecisionResponse
    let len;
    let data = new RequestDecisionResponse(null);
    // Deserialize message field [decision]
    data.decision = _deserializer.uint8(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    return 1;
  }

  static datatype() {
    // Returns string type for a service object
    return 'obj_det/RequestDecisionResponse';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '82fa9987a24a691b2bbef53fe7653353';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    
    # Response: 决策
    uint8 SHUTDOWN = 0
    uint8 RESTART = 1
    uint8 decision
    
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new RequestDecisionResponse(null);
    if (msg.decision !== undefined) {
      resolved.decision = msg.decision;
    }
    else {
      resolved.decision = 0
    }

    return resolved;
    }
};

// Constants for message
RequestDecisionResponse.Constants = {
  SHUTDOWN: 0,
  RESTART: 1,
}

module.exports = {
  Request: RequestDecisionRequest,
  Response: RequestDecisionResponse,
  md5sum() { return '22ce9cd658e2869e68670f5b20101ebc'; },
  datatype() { return 'obj_det/RequestDecision'; }
};
