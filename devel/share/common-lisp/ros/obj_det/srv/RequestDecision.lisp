; Auto-generated. Do not edit!


(cl:in-package obj_det-srv)


;//! \htmlinclude RequestDecision-request.msg.html

(cl:defclass <RequestDecision-request> (roslisp-msg-protocol:ros-message)
  ((best_pose
    :reader best_pose
    :initarg :best_pose
    :type geometry_msgs-msg:PoseStamped
    :initform (cl:make-instance 'geometry_msgs-msg:PoseStamped))
   (target_position
    :reader target_position
    :initarg :target_position
    :type geometry_msgs-msg:PoseStamped
    :initform (cl:make-instance 'geometry_msgs-msg:PoseStamped)))
)

(cl:defclass RequestDecision-request (<RequestDecision-request>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <RequestDecision-request>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'RequestDecision-request)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name obj_det-srv:<RequestDecision-request> is deprecated: use obj_det-srv:RequestDecision-request instead.")))

(cl:ensure-generic-function 'best_pose-val :lambda-list '(m))
(cl:defmethod best_pose-val ((m <RequestDecision-request>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader obj_det-srv:best_pose-val is deprecated.  Use obj_det-srv:best_pose instead.")
  (best_pose m))

(cl:ensure-generic-function 'target_position-val :lambda-list '(m))
(cl:defmethod target_position-val ((m <RequestDecision-request>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader obj_det-srv:target_position-val is deprecated.  Use obj_det-srv:target_position instead.")
  (target_position m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <RequestDecision-request>) ostream)
  "Serializes a message object of type '<RequestDecision-request>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'best_pose) ostream)
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'target_position) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <RequestDecision-request>) istream)
  "Deserializes a message object of type '<RequestDecision-request>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'best_pose) istream)
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'target_position) istream)
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<RequestDecision-request>)))
  "Returns string type for a service object of type '<RequestDecision-request>"
  "obj_det/RequestDecisionRequest")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'RequestDecision-request)))
  "Returns string type for a service object of type 'RequestDecision-request"
  "obj_det/RequestDecisionRequest")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<RequestDecision-request>)))
  "Returns md5sum for a message object of type '<RequestDecision-request>"
  "22ce9cd658e2869e68670f5b20101ebc")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'RequestDecision-request)))
  "Returns md5sum for a message object of type 'RequestDecision-request"
  "22ce9cd658e2869e68670f5b20101ebc")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<RequestDecision-request>)))
  "Returns full string definition for message of type '<RequestDecision-request>"
  (cl:format cl:nil "# Request: 最佳观测位姿 + 目标物体质心位置~%geometry_msgs/PoseStamped best_pose~%geometry_msgs/PoseStamped target_position~%~%~%================================================================================~%MSG: geometry_msgs/PoseStamped~%# A Pose with reference coordinate frame and timestamp~%Header header~%Pose pose~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: geometry_msgs/Pose~%# A representation of pose in free space, composed of position and orientation. ~%Point position~%Quaternion orientation~%~%================================================================================~%MSG: geometry_msgs/Point~%# This contains the position of a point in free space~%float64 x~%float64 y~%float64 z~%~%================================================================================~%MSG: geometry_msgs/Quaternion~%# This represents an orientation in free space in quaternion form.~%~%float64 x~%float64 y~%float64 z~%float64 w~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'RequestDecision-request)))
  "Returns full string definition for message of type 'RequestDecision-request"
  (cl:format cl:nil "# Request: 最佳观测位姿 + 目标物体质心位置~%geometry_msgs/PoseStamped best_pose~%geometry_msgs/PoseStamped target_position~%~%~%================================================================================~%MSG: geometry_msgs/PoseStamped~%# A Pose with reference coordinate frame and timestamp~%Header header~%Pose pose~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: geometry_msgs/Pose~%# A representation of pose in free space, composed of position and orientation. ~%Point position~%Quaternion orientation~%~%================================================================================~%MSG: geometry_msgs/Point~%# This contains the position of a point in free space~%float64 x~%float64 y~%float64 z~%~%================================================================================~%MSG: geometry_msgs/Quaternion~%# This represents an orientation in free space in quaternion form.~%~%float64 x~%float64 y~%float64 z~%float64 w~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <RequestDecision-request>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'best_pose))
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'target_position))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <RequestDecision-request>))
  "Converts a ROS message object to a list"
  (cl:list 'RequestDecision-request
    (cl:cons ':best_pose (best_pose msg))
    (cl:cons ':target_position (target_position msg))
))
;//! \htmlinclude RequestDecision-response.msg.html

(cl:defclass <RequestDecision-response> (roslisp-msg-protocol:ros-message)
  ((decision
    :reader decision
    :initarg :decision
    :type cl:fixnum
    :initform 0))
)

(cl:defclass RequestDecision-response (<RequestDecision-response>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <RequestDecision-response>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'RequestDecision-response)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name obj_det-srv:<RequestDecision-response> is deprecated: use obj_det-srv:RequestDecision-response instead.")))

(cl:ensure-generic-function 'decision-val :lambda-list '(m))
(cl:defmethod decision-val ((m <RequestDecision-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader obj_det-srv:decision-val is deprecated.  Use obj_det-srv:decision instead.")
  (decision m))
(cl:defmethod roslisp-msg-protocol:symbol-codes ((msg-type (cl:eql '<RequestDecision-response>)))
    "Constants for message type '<RequestDecision-response>"
  '((:SHUTDOWN . 0)
    (:RESTART . 1))
)
(cl:defmethod roslisp-msg-protocol:symbol-codes ((msg-type (cl:eql 'RequestDecision-response)))
    "Constants for message type 'RequestDecision-response"
  '((:SHUTDOWN . 0)
    (:RESTART . 1))
)
(cl:defmethod roslisp-msg-protocol:serialize ((msg <RequestDecision-response>) ostream)
  "Serializes a message object of type '<RequestDecision-response>"
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'decision)) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <RequestDecision-response>) istream)
  "Deserializes a message object of type '<RequestDecision-response>"
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'decision)) (cl:read-byte istream))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<RequestDecision-response>)))
  "Returns string type for a service object of type '<RequestDecision-response>"
  "obj_det/RequestDecisionResponse")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'RequestDecision-response)))
  "Returns string type for a service object of type 'RequestDecision-response"
  "obj_det/RequestDecisionResponse")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<RequestDecision-response>)))
  "Returns md5sum for a message object of type '<RequestDecision-response>"
  "22ce9cd658e2869e68670f5b20101ebc")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'RequestDecision-response)))
  "Returns md5sum for a message object of type 'RequestDecision-response"
  "22ce9cd658e2869e68670f5b20101ebc")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<RequestDecision-response>)))
  "Returns full string definition for message of type '<RequestDecision-response>"
  (cl:format cl:nil "~%# Response: 决策~%uint8 SHUTDOWN = 0~%uint8 RESTART = 1~%uint8 decision~%~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'RequestDecision-response)))
  "Returns full string definition for message of type 'RequestDecision-response"
  (cl:format cl:nil "~%# Response: 决策~%uint8 SHUTDOWN = 0~%uint8 RESTART = 1~%uint8 decision~%~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <RequestDecision-response>))
  (cl:+ 0
     1
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <RequestDecision-response>))
  "Converts a ROS message object to a list"
  (cl:list 'RequestDecision-response
    (cl:cons ':decision (decision msg))
))
(cl:defmethod roslisp-msg-protocol:service-request-type ((msg (cl:eql 'RequestDecision)))
  'RequestDecision-request)
(cl:defmethod roslisp-msg-protocol:service-response-type ((msg (cl:eql 'RequestDecision)))
  'RequestDecision-response)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'RequestDecision)))
  "Returns string type for a service object of type '<RequestDecision>"
  "obj_det/RequestDecision")