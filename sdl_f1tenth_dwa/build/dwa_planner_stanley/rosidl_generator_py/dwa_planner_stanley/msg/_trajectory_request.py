# generated from rosidl_generator_py/resource/_idl.py.em
# with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
# generated code does not contain a copyright notice


# Import statements for member types

# Member 'current_state'
# Member 'goal_point'
# Member 'obstacles'
import array  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_TrajectoryRequest(type):
    """Metaclass of message 'TrajectoryRequest'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('dwa_planner_stanley')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'dwa_planner_stanley.msg.TrajectoryRequest')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__trajectory_request
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__trajectory_request
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__trajectory_request
            cls._TYPE_SUPPORT = module.type_support_msg__msg__trajectory_request
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__trajectory_request

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class TrajectoryRequest(metaclass=Metaclass_TrajectoryRequest):
    """Message class 'TrajectoryRequest'."""

    __slots__ = [
        '_header',
        '_current_state',
        '_goal_point',
        '_obstacles',
        '_num_trajectories',
        '_predict_time',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'current_state': 'sequence<float>',
        'goal_point': 'sequence<float>',
        'obstacles': 'sequence<float>',
        'num_trajectories': 'int32',
        'predict_time': 'float',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('float')),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('float')),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('float')),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.current_state = array.array('f', kwargs.get('current_state', []))
        self.goal_point = array.array('f', kwargs.get('goal_point', []))
        self.obstacles = array.array('f', kwargs.get('obstacles', []))
        self.num_trajectories = kwargs.get('num_trajectories', int())
        self.predict_time = kwargs.get('predict_time', float())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.header != other.header:
            return False
        if self.current_state != other.current_state:
            return False
        if self.goal_point != other.goal_point:
            return False
        if self.obstacles != other.obstacles:
            return False
        if self.num_trajectories != other.num_trajectories:
            return False
        if self.predict_time != other.predict_time:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @property
    def header(self):
        """Message field 'header'."""
        return self._header

    @header.setter
    def header(self, value):
        if __debug__:
            from std_msgs.msg import Header
            assert \
                isinstance(value, Header), \
                "The 'header' field must be a sub message of type 'Header'"
        self._header = value

    @property
    def current_state(self):
        """Message field 'current_state'."""
        return self._current_state

    @current_state.setter
    def current_state(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'f', \
                "The 'current_state' array.array() must have the type code of 'f'"
            self._current_state = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 True), \
                "The 'current_state' field must be a set or sequence and each value of type 'float'"
        self._current_state = array.array('f', value)

    @property
    def goal_point(self):
        """Message field 'goal_point'."""
        return self._goal_point

    @goal_point.setter
    def goal_point(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'f', \
                "The 'goal_point' array.array() must have the type code of 'f'"
            self._goal_point = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 True), \
                "The 'goal_point' field must be a set or sequence and each value of type 'float'"
        self._goal_point = array.array('f', value)

    @property
    def obstacles(self):
        """Message field 'obstacles'."""
        return self._obstacles

    @obstacles.setter
    def obstacles(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'f', \
                "The 'obstacles' array.array() must have the type code of 'f'"
            self._obstacles = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, float) for v in value) and
                 True), \
                "The 'obstacles' field must be a set or sequence and each value of type 'float'"
        self._obstacles = array.array('f', value)

    @property
    def num_trajectories(self):
        """Message field 'num_trajectories'."""
        return self._num_trajectories

    @num_trajectories.setter
    def num_trajectories(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'num_trajectories' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'num_trajectories' field must be an integer in [-2147483648, 2147483647]"
        self._num_trajectories = value

    @property
    def predict_time(self):
        """Message field 'predict_time'."""
        return self._predict_time

    @predict_time.setter
    def predict_time(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'predict_time' field must be of type 'float'"
        self._predict_time = value
