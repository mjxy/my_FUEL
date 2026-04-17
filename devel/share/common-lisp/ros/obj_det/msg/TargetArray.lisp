; Auto-generated. Do not edit!


(cl:in-package obj_det-msg)


;//! \htmlinclude TargetArray.msg.html

(cl:defclass <TargetArray> (roslisp-msg-protocol:ros-message)
  ((header
    :reader header
    :initarg :header
    :type std_msgs-msg:Header
    :initform (cl:make-instance 'std_msgs-msg:Header))
   (targets
    :reader targets
    :initarg :targets
    :type (cl:vector obj_det-msg:Target)
   :initform (cl:make-array 0 :element-type 'obj_det-msg:Target :initial-element (cl:make-instance 'obj_det-msg:Target))))
)

(cl:defclass TargetArray (<TargetArray>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <TargetArray>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'TargetArray)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name obj_det-msg:<TargetArray> is deprecated: use obj_det-msg:TargetArray instead.")))

(cl:ensure-generic-function 'header-val :lambda-list '(m))
(cl:defmethod header-val ((m <TargetArray>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader obj_det-msg:header-val is deprecated.  Use obj_det-msg:header instead.")
  (header m))

(cl:ensure-generic-function 'targets-val :lambda-list '(m))
(cl:defmethod targets-val ((m <TargetArray>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader obj_det-msg:targets-val is deprecated.  Use obj_det-msg:targets instead.")
  (targets m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <TargetArray>) ostream)
  "Serializes a message object of type '<TargetArray>"
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'header) ostream)
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'targets))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (roslisp-msg-protocol:serialize ele ostream))
   (cl:slot-value msg 'targets))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <TargetArray>) istream)
  "Deserializes a message object of type '<TargetArray>"
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'header) istream)
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'targets) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'targets)))
    (cl:dotimes (i __ros_arr_len)
    (cl:setf (cl:aref vals i) (cl:make-instance 'obj_det-msg:Target))
  (roslisp-msg-protocol:deserialize (cl:aref vals i) istream))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<TargetArray>)))
  "Returns string type for a message object of type '<TargetArray>"
  "obj_det/TargetArray")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'TargetArray)))
  "Returns string type for a message object of type 'TargetArray"
  "obj_det/TargetArray")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<TargetArray>)))
  "Returns md5sum for a message object of type '<TargetArray>"
  "c63b8372c8d71a981c8e519f6885ada5")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'TargetArray)))
  "Returns md5sum for a message object of type 'TargetArray"
  "c63b8372c8d71a981c8e519f6885ada5")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<TargetArray>)))
  "Returns full string definition for message of type '<TargetArray>"
  (cl:format cl:nil "# Array of Target instances~%# Used to publish the fact_table~%~%Header header~%Target[] targets~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: obj_det/Target~%# Target instance message~%# Represents a detected target object instance~%~%int32 instance_id          # Instance ID~%float64[3] position        # Position [x, y, z] in world frame~%bool is_valid              # false = CANDIDATE, true = VALID~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'TargetArray)))
  "Returns full string definition for message of type 'TargetArray"
  (cl:format cl:nil "# Array of Target instances~%# Used to publish the fact_table~%~%Header header~%Target[] targets~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%================================================================================~%MSG: obj_det/Target~%# Target instance message~%# Represents a detected target object instance~%~%int32 instance_id          # Instance ID~%float64[3] position        # Position [x, y, z] in world frame~%bool is_valid              # false = CANDIDATE, true = VALID~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <TargetArray>))
  (cl:+ 0
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'header))
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'targets) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ (roslisp-msg-protocol:serialization-length ele))))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <TargetArray>))
  "Converts a ROS message object to a list"
  (cl:list 'TargetArray
    (cl:cons ':header (header msg))
    (cl:cons ':targets (targets msg))
))
