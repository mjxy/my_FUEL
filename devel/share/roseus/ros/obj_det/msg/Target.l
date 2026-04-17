;; Auto-generated. Do not edit!


(when (boundp 'obj_det::Target)
  (if (not (find-package "OBJ_DET"))
    (make-package "OBJ_DET"))
  (shadow 'Target (find-package "OBJ_DET")))
(unless (find-package "OBJ_DET::TARGET")
  (make-package "OBJ_DET::TARGET"))

(in-package "ROS")
;;//! \htmlinclude Target.msg.html


(defclass obj_det::Target
  :super ros::object
  :slots (_instance_id _position _is_valid ))

(defmethod obj_det::Target
  (:init
   (&key
    ((:instance_id __instance_id) 0)
    ((:position __position) (make-array 3 :initial-element 0.0 :element-type :float))
    ((:is_valid __is_valid) nil)
    )
   (send-super :init)
   (setq _instance_id (round __instance_id))
   (setq _position __position)
   (setq _is_valid __is_valid)
   self)
  (:instance_id
   (&optional __instance_id)
   (if __instance_id (setq _instance_id __instance_id)) _instance_id)
  (:position
   (&optional __position)
   (if __position (setq _position __position)) _position)
  (:is_valid
   (&optional (__is_valid :null))
   (if (not (eq __is_valid :null)) (setq _is_valid __is_valid)) _is_valid)
  (:serialization-length
   ()
   (+
    ;; int32 _instance_id
    4
    ;; float64[3] _position
    (* 8    3)
    ;; bool _is_valid
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; int32 _instance_id
       (write-long _instance_id s)
     ;; float64[3] _position
     (dotimes (i 3)
       (sys::poke (elt _position i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; bool _is_valid
       (if _is_valid (write-byte -1 s) (write-byte 0 s))
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; int32 _instance_id
     (setq _instance_id (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; float64[3] _position
   (dotimes (i (length _position))
     (setf (elt _position i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;; bool _is_valid
     (setq _is_valid (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;;
   self)
  )

(setf (get obj_det::Target :md5sum-) "cddb7c0d73dcf5eb488b5974b5816fe1")
(setf (get obj_det::Target :datatype-) "obj_det/Target")
(setf (get obj_det::Target :definition-)
      "# Target instance message
# Represents a detected target object instance

int32 instance_id          # Instance ID
float64[3] position        # Position [x, y, z] in world frame
bool is_valid              # false = CANDIDATE, true = VALID

")



(provide :obj_det/Target "cddb7c0d73dcf5eb488b5974b5816fe1")


