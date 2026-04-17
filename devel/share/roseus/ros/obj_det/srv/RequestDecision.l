;; Auto-generated. Do not edit!


(when (boundp 'obj_det::RequestDecision)
  (if (not (find-package "OBJ_DET"))
    (make-package "OBJ_DET"))
  (shadow 'RequestDecision (find-package "OBJ_DET")))
(unless (find-package "OBJ_DET::REQUESTDECISION")
  (make-package "OBJ_DET::REQUESTDECISION"))
(unless (find-package "OBJ_DET::REQUESTDECISIONREQUEST")
  (make-package "OBJ_DET::REQUESTDECISIONREQUEST"))
(unless (find-package "OBJ_DET::REQUESTDECISIONRESPONSE")
  (make-package "OBJ_DET::REQUESTDECISIONRESPONSE"))

(in-package "ROS")

(if (not (find-package "GEOMETRY_MSGS"))
  (ros::roseus-add-msgs "geometry_msgs"))




(defclass obj_det::RequestDecisionRequest
  :super ros::object
  :slots (_best_pose _target_position ))

(defmethod obj_det::RequestDecisionRequest
  (:init
   (&key
    ((:best_pose __best_pose) (instance geometry_msgs::PoseStamped :init))
    ((:target_position __target_position) (instance geometry_msgs::PoseStamped :init))
    )
   (send-super :init)
   (setq _best_pose __best_pose)
   (setq _target_position __target_position)
   self)
  (:best_pose
   (&rest __best_pose)
   (if (keywordp (car __best_pose))
       (send* _best_pose __best_pose)
     (progn
       (if __best_pose (setq _best_pose (car __best_pose)))
       _best_pose)))
  (:target_position
   (&rest __target_position)
   (if (keywordp (car __target_position))
       (send* _target_position __target_position)
     (progn
       (if __target_position (setq _target_position (car __target_position)))
       _target_position)))
  (:serialization-length
   ()
   (+
    ;; geometry_msgs/PoseStamped _best_pose
    (send _best_pose :serialization-length)
    ;; geometry_msgs/PoseStamped _target_position
    (send _target_position :serialization-length)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; geometry_msgs/PoseStamped _best_pose
       (send _best_pose :serialize s)
     ;; geometry_msgs/PoseStamped _target_position
       (send _target_position :serialize s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; geometry_msgs/PoseStamped _best_pose
     (send _best_pose :deserialize buf ptr-) (incf ptr- (send _best_pose :serialization-length))
   ;; geometry_msgs/PoseStamped _target_position
     (send _target_position :deserialize buf ptr-) (incf ptr- (send _target_position :serialization-length))
   ;;
   self)
  )

(intern "*SHUTDOWN*" (find-package "OBJ_DET::REQUESTDECISIONRESPONSE"))
(shadow '*SHUTDOWN* (find-package "OBJ_DET::REQUESTDECISIONRESPONSE"))
(defconstant obj_det::RequestDecisionResponse::*SHUTDOWN* 0)
(intern "*RESTART*" (find-package "OBJ_DET::REQUESTDECISIONRESPONSE"))
(shadow '*RESTART* (find-package "OBJ_DET::REQUESTDECISIONRESPONSE"))
(defconstant obj_det::RequestDecisionResponse::*RESTART* 1)

(defun obj_det::RequestDecisionResponse-to-symbol (const)
  (cond
        ((= const 0) 'obj_det::RequestDecisionResponse::*SHUTDOWN*)
        ((= const 1) 'obj_det::RequestDecisionResponse::*RESTART*)
        (t nil)))

(defclass obj_det::RequestDecisionResponse
  :super ros::object
  :slots (_decision ))

(defmethod obj_det::RequestDecisionResponse
  (:init
   (&key
    ((:decision __decision) 0)
    )
   (send-super :init)
   (setq _decision (round __decision))
   self)
  (:decision
   (&optional __decision)
   (if __decision (setq _decision __decision)) _decision)
  (:serialization-length
   ()
   (+
    ;; uint8 _decision
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; uint8 _decision
       (write-byte _decision s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; uint8 _decision
     (setq _decision (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;;
   self)
  )

(defclass obj_det::RequestDecision
  :super ros::object
  :slots ())

(setf (get obj_det::RequestDecision :md5sum-) "22ce9cd658e2869e68670f5b20101ebc")
(setf (get obj_det::RequestDecision :datatype-) "obj_det/RequestDecision")
(setf (get obj_det::RequestDecision :request) obj_det::RequestDecisionRequest)
(setf (get obj_det::RequestDecision :response) obj_det::RequestDecisionResponse)

(defmethod obj_det::RequestDecisionRequest
  (:response () (instance obj_det::RequestDecisionResponse :init)))

(setf (get obj_det::RequestDecisionRequest :md5sum-) "22ce9cd658e2869e68670f5b20101ebc")
(setf (get obj_det::RequestDecisionRequest :datatype-) "obj_det/RequestDecisionRequest")
(setf (get obj_det::RequestDecisionRequest :definition-)
      "# Request: 最佳观测位姿 + 目标物体质心位置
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
---

# Response: 决策
uint8 SHUTDOWN = 0
uint8 RESTART = 1
uint8 decision

")

(setf (get obj_det::RequestDecisionResponse :md5sum-) "22ce9cd658e2869e68670f5b20101ebc")
(setf (get obj_det::RequestDecisionResponse :datatype-) "obj_det/RequestDecisionResponse")
(setf (get obj_det::RequestDecisionResponse :definition-)
      "# Request: 最佳观测位姿 + 目标物体质心位置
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
---

# Response: 决策
uint8 SHUTDOWN = 0
uint8 RESTART = 1
uint8 decision

")



(provide :obj_det/RequestDecision "22ce9cd658e2869e68670f5b20101ebc")


