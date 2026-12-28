from __future__ import annotations
from typing import Self, Sequence, SupportsFloat, SupportsInt, SupportsIndex  # Built into Python 3.11+. For older versions, use -> "NetworkServer":

import ntcore
from wpilib import Field2d
from wpimath.kinematics import ChassisSpeeds


class NetworkTableInterface:
    def __init__(self, table: ntcore.NetworkTable) -> None:
        self.table = table
        self.options = ntcore.PubSubOptions(periodic=0.02)
        self.queue_options = ntcore.PubSubOptions(periodic=0.02, pollStorage=16)
        
        self.bool_publishers: dict[str, ntcore.BooleanPublisher] = {}
        
        self.int_publishers: dict[str, ntcore.IntegerPublisher] = {}
        
        self.int_list_publishers: dict[str, ntcore.IntegerArrayPublisher] = {}
        
        self.double_publishers: dict[str, ntcore.DoublePublisher] = {}
        
        self.double_list_publishers: dict[str, ntcore.DoubleArrayPublisher] = {}
        
        self.field_publishers: dict[str, dict[str, ntcore.DoubleArrayPublisher]] = {}
        
        self.string_list_publishers: dict[str, ntcore.StringArrayPublisher] = {}
        
        self.string_subsribers: dict[str, ntcore.StringSubscriber] = {}
        
        self.double_list_subsribers: dict[str, ntcore.DoubleArraySubscriber] = {}
        
        self.int_subscribers: dict[str, ntcore.IntegerSubscriber] = {}
        
        self.double_list_subscribers: dict[str, ntcore.DoubleArraySubscriber] = {}
        
        self.raw_queue_subscribers: dict[str, ntcore.RawSubscriber] = {}
        
        self.sub_tables: dict[str, NetworkTableInterface] = {}
    
    def get_synced_time(self) -> float:
        offset = self.inst.getServerTimeOffset()
        
        if offset is None:
            offset = 0
        
        return ntcore._now() + offset
    
    def set_bool(self, key: str, value: bool) -> None:
        if key not in self.bool_publishers:
            self.bool_publishers[key] = self.table.getBooleanTopic(key).publish(self.options)
        
        self.bool_publishers[key].set(value)
    
    def set_int(self, key: str, value: int) -> None:
        if key not in self.int_publishers:
            self.int_publishers[key] = self.table.getIntegerTopic(key).publish(self.options)
        
        self.int_publishers[key].set(value)
    
    def set_int_list(self, key: str, value: Sequence[SupportsInt | SupportsIndex]) -> None:
        if key not in self.int_list_publishers:
            self.int_list_publishers[key] = self.table.getIntegerArrayTopic(key).publish(self.options)
        
        self.int_list_publishers[key].set(list(value))
    
    def set_float(self, key: str, value: float) -> None:
        if key not in self.double_publishers:
            self.double_publishers[key] = self.table.getDoubleTopic(key).publish(self.options)
        
        self.double_publishers[key].set(value)
    
    def set_float_list(self, key: str, value: Sequence[SupportsFloat | SupportsIndex]) -> None:
        if key not in self.double_list_publishers:
            self.double_list_publishers[key] = self.table.getDoubleArrayTopic(key).publish(self.options)
        
        self.double_list_publishers[key].set(value)
    
    def set_string_list(self, key: str, list: list[str]):
        if key not in self.string_list_publishers:
            self.string_list_publishers[key] = self.table.getStringArrayTopic(key).publish(self.options)
        
        self.string_list_publishers[key].set(list)
    
    def set_field(self, key: str, field: Field2d, velocity: ChassisSpeeds):
        if key not in self.field_publishers:
            self.field_publishers[key] = {}
            
            field_table = self.table.getSubTable(key)
            
            self.field_publishers[key]["robot"] = field_table.getDoubleArrayTopic("robot").publish(self.options)
            self.field_publishers[key]["velocity"] = field_table.getDoubleArrayTopic("velocity").publish(self.options)
            self.field_publishers[key]["target-velocity"] = field_table.getDoubleArrayTopic("target-velocity").publish(self.options)
            self.field_publishers[key]["trajectory"] = field_table.getDoubleArrayTopic("trajectory").publish(self.options)
        
        pose = field.getRobotPose()
        
        self.field_publishers[key]["robot"].set([
            pose.X(),
            pose.Y(),
            pose.rotation().degrees(),
        ])
        
        self.field_publishers[key]["target-velocity"].set([
            velocity.vx,
            velocity.vy,
            velocity.omega,
        ])
        
        targetVelocity = field.getObject("target-velocity").getPose()
        
        self.field_publishers[key]["target-velocity"].set([
            targetVelocity.X(),
            targetVelocity.Y(),
            targetVelocity.rotation().degrees(),
        ])
        
        flat_trajectory = []
        
        trajectory_poses = field.getObject("trajectory").getPoses()
        
        for pose in trajectory_poses:
            flat_trajectory.append(pose.X())
            flat_trajectory.append(pose.Y())
            flat_trajectory.append(pose.rotation().degrees())
        
        self.field_publishers[key]["trajectory"].set(flat_trajectory)
    
    def get_string(self, key: str) -> str:
        if key not in self.string_subsribers:
            self.string_subsribers[key] = self.table.getStringTopic(key).subscribe("")
        
        return self.string_subsribers[key].get()
    
    def get_int(self, key: str) -> int:
        if key not in self.int_subscribers:
            self.int_subscribers[key] = self.table.getIntegerTopic(key).subscribe(1)
        
        return self.int_subscribers[key].get()
    
    def get_float_list(self, key: str) -> list[float]:
        if key not in self.double_list_subscribers:
            self.double_list_subscribers[key] = self.table.getDoubleArrayTopic(key).subscribe([])
        
        return self.double_list_subscribers[key].get()
    
    def get_raw_queue(self, key: str) -> list[ntcore.TimestampedRaw]:
        if key not in self.raw_queue_subscribers:
            self.raw_queue_subscribers[key] = self.table.getRawTopic(key).subscribe(
                "raw",
                b"",
                options=self.queue_options,
            )
        
        return self.raw_queue_subscribers[key].readQueue()
    
    def get_sub_table(self, key: str) -> NetworkTableInterface:
        if key not in self.sub_tables:
            self.sub_tables[key] = NetworkTableInterface(self.table.getSubTable(key))
        return self.sub_tables[key]


class NetworkServer(NetworkTableInterface):
    _instance = None
    
    def __init__(self) -> None:
        if NetworkServer._instance is not None:
            raise RuntimeError("Use NetworkServer.getInstance() instead of the constructor.")
        
        inst = ntcore.NetworkTableInstance.getDefault()
        
        super().__init__(inst.getTable("datatable"))
    
    @classmethod
    def get_instance(cls) -> Self:
        if cls._instance is None:
            cls._instance = cls()
        return cls._instance
