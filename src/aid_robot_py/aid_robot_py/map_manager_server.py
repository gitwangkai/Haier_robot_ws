import base64
import cv2
import json
import math
import numpy as np
import os
import rclpy
from rclpy.executors import ExternalShutdownException
import time
import yaml
from ament_index_python.packages import get_package_prefix
from aid_robot_msgs.srv import MapImage
from aid_robot_msgs.srv import MapLinkedDataList
from aid_robot_msgs.srv import MapList
from aid_robot_msgs.srv import MapOperationAdd
from aid_robot_msgs.srv import OperationAdd
from aid_robot_msgs.srv import OperationDelete
from aid_robot_msgs.srv import OperationGet
from aid_robot_msgs.srv import OperationUpdate
from aid_robot_msgs.srv import ForbiddenGet
from aid_robot_msgs.srv import GetCurrentForbidden
from aid_robot_msgs.srv import SetCurrentMap, GetCurrentMap
from aid_robot_msgs.srv import GetCurrentForbidden
from aid_robot_msgs.msg import StartToEndPoint as ForbiddenLine
from aid_robot_msgs.srv import GetDockPose, SetDockPose
from aid_robot_msgs.msg import AidPoses,AidPose
from aid_robot_msgs.msg import PathRecord
from aid_robot_msgs.srv import PointGet
from aid_robot_msgs.srv import ForbiddenSet
from aid_robot_msgs.srv import MapDataInherit
from aid_robot_msgs.srv import PathSave, PathGet, PathList, PathDelete

from geometry_msgs.msg import Pose, Point, Quaternion, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path, MapMetaData
from rclpy.node import Node

from .db import SQLite


class MapManagerNode(Node):
    def __init__(self):
        super().__init__("map_manager_server")
        db_file_path = os.path.expanduser("~")+"/maps/db.sqlite"
        sql_file_dir = os.path.expanduser("~")+"/maps"
        
        if os.path.exists(sql_file_dir) is False:
            os.makedirs(sql_file_dir, exist_ok=True)
            print(f"create dir {sql_file_dir}")

        self.conn = SQLite(db_file_path)
        self._ensure_path_table()
        self._ensure_forbidden_unique()
        # self.declare_parameter("map_manager_server")
        # self.map_path = self.get_parameter("map_path").get_parameter_value().string_array_value

        # 地图操作
        self.create_service(MapOperationAdd, "add_map", self.add_map_callback)
        self.create_service(OperationDelete, "delete_map", self.delete_data_callback)
        self.create_service(OperationUpdate, "update_map", self.update_data_callback)
        self.create_service(MapList, "get_map_list", self.get_map_list_callback)
        self.create_service(MapImage, "get_map_image", self.get_map_image_callback)
        self.create_service(SetCurrentMap, "set_current_map_id", self.set_current_map_callback)
        self.create_service(GetCurrentMap, "get_current_map_id", self.get_current_map_callback)

        # 位置点操作
        self.create_service(OperationGet, "get_waypoint", self.get_data_callback)
        self.create_service(OperationAdd, "add_waypoint", self.add_data_callback)
        self.create_service(OperationDelete, "delete_waypoint", self.delete_data_callback)
        self.create_service(OperationUpdate, "update_waypoint", self.update_data_callback)
        self.create_service(MapLinkedDataList, "get_map_waypoint_list", self.get_data_list_callback)

        # 单点
        self.create_service(PointGet, "get_point", self.get_point_callback)
        self.create_service(OperationAdd, "add_point", self.add_data_callback)
        self.create_service(OperationDelete, "delete_point", self.delete_data_callback)
        self.create_service(OperationUpdate, "update_point", self.update_point_callback)
        self.create_service(MapLinkedDataList, "get_map_point_list", self.get_data_list_callback)

        # 录制路径操作
        self.create_service(PathSave, "save_path", self.save_path_callback)
        self.create_service(PathGet, "get_path", self.get_path_callback)
        self.create_service(PathList, "get_path_list", self.get_path_list_callback)
        self.create_service(PathDelete, "delete_path", self.delete_path_callback)

        # 禁行线操作
        self.create_service(ForbiddenGet, "get_forbidden", self.get_forbidden_callback)
        self.create_service(ForbiddenSet, "set_forbidden", self.set_forbidden_callback)
        # 前端使用 add_forbidden / update_forbidden 两个名字(见 test_set_forbidden_client.py)，
        # 之前只注册了 set_forbidden，导致前端画完禁行线保存时服务不存在、数据从未落库
        self.create_service(ForbiddenSet, "add_forbidden", self.add_forbidden_callback)
        self.create_service(ForbiddenSet, "update_forbidden", self.update_forbidden_callback)
        self.create_service(OperationDelete, "delete_forbidden", self.delete_data_callback)
        self.create_service(GetCurrentForbidden, "get_current_forbidden", self.get_current_forbidden)

        self.add_service = self.create_service(SetDockPose, 'set_dock_pose', self.set_dock_pose_callback)
        self.get_service = self.create_service(GetDockPose, 'get_dock_pose', self.get_dock_pose_callback)

        # 地图数据继承：继续建图生成的新地图继承源地图的导航点位/巡逻点位/禁行线/路径/桩位姿
        self.create_service(MapDataInherit, "inherit_map_data", self.inherit_map_data_callback)

    def _ensure_path_table(self):
        self.conn.execSQL(
            "CREATE TABLE IF NOT EXISTS path("
            "id integer primary key autoincrement,"
            "map_id integer,"
            "name text,"
            "point_list text,"
            "frame_id text,"
            "create_timestamp int,"
            "edit_timestamp int,"
            "creator_id int)"
        )

    def _ensure_forbidden_unique(self):
        """保证一张地图只有一条禁行线记录

        历史版本/多实例同时运行时可能写入重复行，这里清理重复行并加唯一索引
        （重复行会导致前端读到旧数据、继承时复制多余记录）。
        """
        try:
            self.conn.execSQL(
                "delete from forbidden where id not in "
                "(select min(id) from forbidden group by map_id)")
            self.conn.execSQL(
                "create unique index if not exists idx_forbidden_map_id "
                "on forbidden(map_id)")
        except Exception as e:
            self.get_logger().warning(f"ensure forbidden unique failed: {e}")

    def is_map_id_exist(self, map_id: int) -> bool:
        """
        Check if a map_id exists in the map table
        """
        sql_check_map_id = "SELECT 1 FROM map WHERE id = ?"
        result = self.conn.execSQL(sql_check_map_id, (map_id,))
        return len(result) > 0

    def _forbidden_request_points(self, request):
        """把请求里的 lines 归一化成 JSON 可序列化的点对列表"""
        if (hasattr(request, 'lines') and isinstance(request.lines, list)
                and len(request.lines) > 0):
            first = request.lines[0]
            if hasattr(first, 'start') and hasattr(first, 'end'):
                return self.__forbiddenlines_to_point_list(request.lines)
            return list(request.lines)
        return []

    def _stored_forbidden_points(self, map_id: int):
        """读取已保存的禁行线，兼容历史空字符串/坏 JSON"""
        result = self.conn.execSQL(
            "select point_list from forbidden where map_id=?", (map_id,))
        if not result:
            return []
        raw = result[0].get("point_list") or ""
        if not raw.strip():
            return []
        try:
            points = json.loads(raw)
        except Exception as e:
            self.get_logger().warning(
                f"forbidden point_list of map {map_id} is invalid json: {e}")
            return []
        return points if isinstance(points, list) else []

    def _write_forbidden(self, map_id: int, frame_id: str, point_list) -> None:
        """一张地图只保留一条禁行线记录：存在则更新，不存在则插入"""
        existing = self.conn.execSQL(
            "select id from forbidden where map_id=?", (map_id,))
        now = int(time.time())
        if len(existing) > 0:
            self.conn.execSQL(
                "update forbidden set frame_id=?, point_list=?, edit_timestamp=? "
                "where map_id=?",
                (frame_id, json.dumps(point_list), now, map_id))
        else:
            self.conn.execSQL(
                "insert into forbidden(map_id, frame_id, point_list, create_timestamp, "
                "edit_timestamp, creator_id) values(?, ?, ?, ?, ?, ?)",
                (map_id, frame_id, json.dumps(point_list), now, now, 0))

    @staticmethod
    def _forbidden_segments_equal(a, b, tol: float = 1e-3) -> bool:
        """判断两条线段是否相同（忽略起终点顺序），用于追加时去重"""
        def same_point(p, q):
            try:
                return (abs(float(p.get("x", 0.0)) - float(q.get("x", 0.0))) <= tol
                        and abs(float(p.get("y", 0.0)) - float(q.get("y", 0.0))) <= tol)
            except Exception:
                return False

        if not isinstance(a, dict) or not isinstance(b, dict):
            return False
        if "start" not in a or "end" not in a or "start" not in b or "end" not in b:
            return False
        return ((same_point(a["start"], b["start"]) and same_point(a["end"], b["end"]))
                or (same_point(a["start"], b["end"]) and same_point(a["end"], b["start"])))

    def set_forbidden_callback(self, request, response):
        """整张地图的禁行线整体覆盖保存"""
        return self._save_forbidden(request, response, mode="replace")

    def update_forbidden_callback(self, request, response):
        """前端接口：整体覆盖保存禁行线，lines 为空表示清空该地图的禁行线"""
        return self._save_forbidden(request, response, mode="replace")

    def add_forbidden_callback(self, request, response):
        """前端接口：追加禁行线（与已保存的线段去重，避免重复下发整表时重复添加）"""
        return self._save_forbidden(request, response, mode="append")

    def _save_forbidden(self, request, response, mode: str = "replace"):
        """禁行线保存的公共实现

        mode="replace": 用请求中的线段整体覆盖（前端 update_forbidden/set_forbidden）
        mode="append":  在已保存线段后追加并去重（前端 add_forbidden）
        """
        if not self.is_map_id_exist(request.map_id):
            response.success = False
            response.message = f"Map ID {request.map_id} does not exist."
            self.get_logger().error(response.message)
            return response

        try:
            new_points = self._forbidden_request_points(request)
            if mode == "append":
                point_list = self._stored_forbidden_points(request.map_id)
                for item in new_points:
                    if not any(self._forbidden_segments_equal(item, exist)
                               for exist in point_list):
                        point_list.append(item)
            else:
                point_list = new_points

            self._write_forbidden(request.map_id, request.frame_id, point_list)
            response.success = True
            action = "added" if mode == "append" else "updated"
            response.message = (f"Successfully {action} forbidden lines: "
                                f"{request.map_id}, total {len(point_list)}")
            self.get_logger().info(response.message)
        except Exception as e:
            response.success = False
            response.message = f"Failed to save forbidden lines: {str(e)}"
            self.get_logger().error(response.message)

        return response

    def set_dock_pose_callback(self, request, response):
        """
        Handle service requests to add dock pose
        """
        try:
            sql_set_dock_pose = "INSERT OR REPLACE INTO dock_poses (map_id, position_x, position_y, position_z, orientation_x, orientation_y, orientation_z, orientation_w) VALUES (?, ?, ?, ?, ?, ?, ?, ?)"
            self.conn.execSQL(sql_set_dock_pose, (
                request.map_id, request.point.position.x, request.point.position.y, request.point.position.z,
                request.point.orientation.x, request.point.orientation.y,
                request.point.orientation.z, request.point.orientation.w
            ))
            response.success = True
            response.message = f"Successfully added dock pose: {request.map_id}"
            self.get_logger().info(response.message)
        except Exception as e:
            response.success = False
            response.message = f"Failed to add dock pose: {str(e)}"
            self.get_logger().error(response.message)

        return response

    def get_dock_pose_callback(self, request, response):
        """
        Handle service requests to get a dock pose
        """
        try:
            sql_get_dock_pose = "SELECT position_x, position_y, position_z, orientation_x, orientation_y, orientation_z, orientation_w FROM dock_poses WHERE map_id = ?"
            result = self.conn.execSQL(sql_get_dock_pose, (request.map_id,))
            if result:
                point_data = result[0]
                response.point = Pose()
                response.point.position.x = point_data['position_x']
                response.point.position.y = point_data['position_y']
                response.point.position.z = point_data['position_z']
                response.point.orientation.x = point_data['orientation_x']
                response.point.orientation.y = point_data['orientation_y']
                response.point.orientation.z = point_data['orientation_z']
                response.point.orientation.w = point_data['orientation_w']

                response.success = True
                response.message = f"Found dock pose: {request.map_id}"
                self.get_logger().debug(response.message)
            else:
                response.success = False
                response.message = f"No dock pose found with map_id: {request.map_id}"
                self.get_logger().warning(response.message)
        except Exception as e:
            response.success = False
            response.message = f"Failed to get dock pose: {str(e)}"
            self.get_logger().error(response.message)

        return response

    # 继承的关联数据表: (表名, 是否有 name 字段)
    MAP_INHERIT_TABLES = (
        ("waypoint", False),       # 导航/巡逻点位
        ("waypoint_node", False),  # 单点
        ("forbidden", False),      # 禁行线
        ("path", True),            # 录制路径
    )

    def _get_current_map_id_from_db(self) -> int:
        result = self.conn.execSQL("select id from current_map")
        if not result:
            return 0
        return int(result[0].get("id", 0))

    def _table_has_data(self, table: str, map_id: int) -> bool:
        """判断目标地图在该表是否已有"有效"数据，有效才跳过继承

        前端在切换地图时会先把空数据写进新地图（例如 forbidden 的 point_list='[]'），
        这类占位记录不算已有数据，否则继续建图的继承会被整表跳过。
        """
        if table == "dock_poses":
            result = self.conn.execSQL(
                "select 1 from dock_poses where map_id=? limit 1", (map_id,))
            return len(result) > 0

        rows = self.conn.execSQL(
            f"select point_list from {table} where map_id=?", (map_id,))
        for row in rows:
            raw = row.get("point_list") or ""
            if not raw.strip():
                continue
            try:
                points = json.loads(raw)
            except Exception:
                # 内容不是合法 JSON 时按"有数据"处理，避免误删
                return True
            if isinstance(points, list) and len(points) == 0:
                continue
            return True
        return False

    def _copy_map_table(self, table: str, source_map_id: int, target_map_id: int,
                        has_name: bool = False) -> int:
        """把源地图在 table 中的数据复制给目标地图，目标地图已有有效数据时不覆盖"""
        if self._table_has_data(table, target_map_id):
            self.get_logger().info(
                f"inherit map data: {table} of map {target_map_id} is not empty, skip")
            return 0

        columns = ["map_id", "point_list", "frame_id", "create_timestamp",
                   "edit_timestamp", "creator_id"]
        if has_name:
            columns.insert(2, "name")
        select_columns = [column for column in columns if column != "map_id"]

        rows = self.conn.execSQL(
            f"select {', '.join(select_columns)} from {table} where map_id=?",
            (source_map_id,))
        if not rows:
            return 0

        # 目标地图此前可能只有空的占位记录，先清掉再写入继承数据
        self.conn.execSQL(f"delete from {table} where map_id=?", (target_map_id,))

        if table == "forbidden":
            # 禁行线一张地图只保留一条记录，复用 _write_forbidden 保证幂等
            frame_id = rows[0]["frame_id"] or "map"
            points = []
            for row in rows:
                raw = row["point_list"] or ""
                if not raw.strip():
                    continue
                try:
                    loaded = json.loads(raw)
                except Exception:
                    continue
                if isinstance(loaded, list):
                    points.extend(loaded)
            self._write_forbidden(target_map_id, frame_id, points)
            self.get_logger().info(
                f"inherit map data: copied {len(rows)} rows of {table} "
                f"from map {source_map_id} to map {target_map_id} "
                f"({len(points)} lines)")
            return len(rows)

        now = int(time.time())
        placeholders = ", ".join(["?"] * len(columns))
        insert_sql = (f"insert into {table}({', '.join(columns)}) "
                      f"values({placeholders})")
        for row in rows:
            values = [target_map_id]
            for column in select_columns:
                # 新建记录的编辑时间取当前时间，其余字段保持与源地图一致
                values.append(now if column == "edit_timestamp" else row[column])
            self.conn.execSQL(insert_sql, tuple(values))

        self.get_logger().info(
            f"inherit map data: copied {len(rows)} rows of {table} "
            f"from map {source_map_id} to map {target_map_id}")
        return len(rows)

    def _copy_dock_pose(self, source_map_id: int, target_map_id: int) -> int:
        """目标地图没有桩位姿时才继承源地图的桩位姿，避免覆盖新地图上已标定的桩位姿"""
        columns = ["position_x", "position_y", "position_z", "orientation_x",
                   "orientation_y", "orientation_z", "orientation_w"]
        if self._table_has_data("dock_poses", target_map_id):
            self.get_logger().info(
                f"inherit map data: dock pose of map {target_map_id} already exists, skip")
            return 0

        result = self.conn.execSQL(
            f"select {', '.join(columns)} from dock_poses where map_id=?",
            (source_map_id,))
        if not result:
            return 0

        row = result[0]
        values = [target_map_id] + [row[column] for column in columns]
        placeholders = ", ".join(["?"] * len(values))
        self.conn.execSQL(
            f"INSERT OR REPLACE INTO dock_poses (map_id, {', '.join(columns)}) "
            f"VALUES ({placeholders})", tuple(values))
        self.get_logger().info(
            f"inherit map data: copied dock pose from map {source_map_id} "
            f"to map {target_map_id}")
        return 1

    def inherit_map_data_callback(self, request, response):
        """把源地图的导航点位/巡逻点位/禁行线/录制路径/桩位姿继承给目标地图

        继续建图（continue_mapping）时新地图是在原地图的基础上扩建的，坐标系一致，
        因此原地图的点位、禁行线、录制路径可以直接复用。
        """
        response.target_map_id = 0
        response.copied_records = 0
        source_map_id = int(request.source_map_id)
        target_map_id = int(request.target_map_id)

        try:
            if source_map_id == 0:
                response.success = False
                response.message = "source_map_id is required"
                self.get_logger().error(response.message)
                return response

            if target_map_id == 0:
                target_map_id = self._get_current_map_id_from_db()
                if target_map_id == 0:
                    response.success = False
                    response.message = "no current map, target_map_id is required"
                    self.get_logger().error(response.message)
                    return response
            response.target_map_id = target_map_id

            if source_map_id == target_map_id:
                # 继续建图后覆盖保存到同一张地图，数据本来就在，无需继承
                response.success = True
                response.message = (f"source map {source_map_id} is the target map, "
                                    f"skip inherit")
                return response

            if not self.is_map_id_exist(source_map_id):
                response.success = False
                response.message = f"Map ID {source_map_id} does not exist."
                self.get_logger().error(response.message)
                return response
            if not self.is_map_id_exist(target_map_id):
                response.success = False
                response.message = f"Map ID {target_map_id} does not exist."
                self.get_logger().error(response.message)
                return response

            copied_records = 0
            for table, has_name in self.MAP_INHERIT_TABLES:
                copied_records += self._copy_map_table(
                    table, source_map_id, target_map_id, has_name)
            copied_records += self._copy_dock_pose(source_map_id, target_map_id)

            response.success = True
            response.copied_records = copied_records
            response.message = (f"inherit map data from map {source_map_id} to map "
                                f"{target_map_id} done, {copied_records} records copied")
            self.get_logger().info(response.message)
        except Exception as e:
            response.success = False
            response.message = f"inherit map data failed: {str(e)}"
            self.get_logger().error(response.message)

        return response

    def _set_current_map(self, map_id: int) -> bool:
        # 将指定 map_id 设置为当前地图（清空 current_map 表后重新插入）
        try:
            sql_clear_current_map = "delete from current_map"
            self.conn.execSQL(sql_clear_current_map)

            sql_get_map_file = "select file_path, name from map where id=?"
            result = self.conn.execSQL(sql_get_map_file, (map_id,))
            if not result:
                self.get_logger().error(f"set current map failed: map id {map_id} not found")
                return False

            sql_insert_current_map = "insert into current_map(id, file_path, name) values(?, ?, ?)"
            self.conn.execSQL(sql_insert_current_map, (map_id, result[0]["file_path"], result[0]["name"]))
            self.get_logger().info(f"set current map to id={map_id} name={result[0]['name']}")
            return True
        except Exception as e:
            self.get_logger().error(f"set current map failed: {e}")
            return False

    def set_current_map_callback(self, request, response):
        # 设置为当前地图接口
        try:
            response.success = self._set_current_map(request.id)
        except Exception as e:
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
        return response

    def get_current_map_callback(self, request, response):
        # 请求当前地图接口
        try:
            #print("get_current_map in") # debug print
            sql_get_current = "select id, file_path, name from current_map"
            result = self.conn.execSQL(sql_get_current)
        except Exception as e:
            #print("get_current_map error") # debug print
            response.success = False
            response.map_id = 0
            response.map_file = ""
            response.map_name = ""
        else:
            response.success = len(result) > 0
            if response.success:
                #print("get_current_map ok") # debug print
                _ = result[0]
                response.map_id = _.get("id", 0)
                response.map_file = _.get("file_path", "")
                response.map_name = _.get("name", "")
            else:
                #print("no current map") # debug print
                response.map_id = 0
                response.map_file = ""
                response.map_name = ""
        return response

    def add_map_callback(self, request, response):
        #print("add_map in") # debug print
        try:
            map_name = request.map_name.strip()
            file_path = home_dir = os.path.expanduser("~") + request.map_file.strip()
            creator_id = 0
            sql_check_map_name = "select 1 from map where name=? and creator_id=?"
            result = self.conn.execSQL(sql_check_map_name, (map_name, creator_id))
            if len(result) > 0:
                # print("add_map failed") # debug print
                response.success = False
                response.message = "map name duplicated"
            else:
                # 判断新增的地图文件是否存在
                if os.path.exists(f"{file_path}.yaml"):
                    sql_add_map = "insert into map(name, file_path, create_timestamp, edit_timestamp, creator_id) values(?, ?, ?, ?, ?)"
                    now = int(time.time())
                    self.conn.execSQL(sql_add_map, (map_name, file_path, now, now, creator_id))
                    # 保存地图后自动设置为当前地图
                    sql_get_new_id = "select id from map where name=? and creator_id=?"
                    id_result = self.conn.execSQL(sql_get_new_id, (map_name, creator_id))
                    if id_result:
                        new_map_id = id_result[0]["id"]
                        self._set_current_map(new_map_id)
                    else:
                        self.get_logger().error(f"add_map succeeded but failed to query id for {map_name}")
                    response.success = True
                    response.message = "ok"
                    #print("add_map ok") # debug print
                else:
                    # print("add_map not exists") # debug print
                    response.success = False
                    response.message = "map file not exists"
        except Exception as e:
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
            response.message = "error"
            #print("add_map error") # debug print
        return response

    def get_map_image_callback(self, request, response):
        #print("get_map_image in") # debug print
        # 默认状态 / 没找到地图记录 / 查询出现问题，都是以下值作为返回值
        response.success = False
        response.map = OccupancyGrid()
        response.map_file = ""
        # 通过地图id，查找地图文件路径
        map_id = (request.id,)
        try:
            sql_query_map_file = "select file_path from map where id=?"
            result = self.conn.execSQL(sql_query_map_file, map_id)
        except Exception as e:
            # todo: 记录详细错误信息到日志
            print(e)
            #print("get_map_image error") # debug print
        else:
            print(f"select map:{result}, {len(result)}")
            if len(result) > 0:
                print("get_map_image in2") # debug print
                _ = result[0]
                map_yaml_file = "{}.yaml".format(_["file_path"])
                response.success = os.path.exists(map_yaml_file)
                response.map_file = _["file_path"]
                if response.success:
                    # 打开 filepath，并转成 nav_msgs/OccupancyGrid 类型
                    self.__map_pgm_to_grid(map_yaml_file, response.map)
                    #print("get_map_image ok") # debug print
            print("get_map_image out") # debug print
        return response

    def get_map_list_callback(self, request, response):
        #print("get_map_list in") # debug print
        # 查询地图列表
        try:
            sql_query_map_list = "select id, name, file_path, create_timestamp from map where creator_id=0"
            result = self.conn.execSQL(sql_query_map_list)

            response.success = True
            if len(result) > 0:
                response.map_list = json.dumps(result)
                #print("get_map_list ok") # debug print

            else:
                response.map_list = json.dumps([])
                #print("get_map_list no map") # debug print
        except Exception as e:
            #print("get_map_list error") # debug print
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
            response.map_list = json.dumps([])

        return response

    def get_data_callback(self, request, response):
        #print("get_data in") # debug print
        data_id = (request.id,)
        sql_get_data = f"select id, frame_id, point_list from {request.data_type} where id=?"
        try:
            result = self.conn.execSQL(sql_get_data, data_id)
            response.success = len(result) > 0
            if response.success:
                #print("get_data ok") # debug print
                _ = result[0]
                try:
                    raw_pts = json.loads(_["point_list"]) if _["point_list"] else []
                except Exception:
                    raw_pts = []
                response.message = self.__point_list_to_path(_["frame_id"], raw_pts)
            else:
                #print("get_data no data") # debug print
                empty_path = Path()
                empty_path.header.frame_id = "map"
                empty_path.header.stamp = self.get_clock().now().to_msg()
                response.message = empty_path
        except Exception as e:
            #print("get_data error") # debug print
            print("get_data error:", e)
            response.success = False
            empty_path = Path()
            empty_path.header.frame_id = "map"
            empty_path.header.stamp = self.get_clock().now().to_msg()
            response.message = empty_path

        return response

    def save_path_callback(self, request, response):
        if not self.is_map_id_exist(request.map_id):
            response.success = False
            response.message = f"Map ID {request.map_id} does not exist"
            return response
        if len(request.path.poses) < 2:
            response.success = False
            response.message = "Path must contain at least 2 poses"
            return response

        name = request.name.strip() or time.strftime("path_%Y%m%d_%H%M%S")
        frame_id = request.path.header.frame_id or "map"
        point_list = json.dumps(self.__path_to_point_list(request.path))
        now = int(time.time())
        try:
            self.conn.execSQL(
                "insert into path(map_id, name, point_list, frame_id, "
                "create_timestamp, edit_timestamp, creator_id) "
                "values (?, ?, ?, ?, ?, ?, ?)",
                (request.map_id, name, point_list, frame_id, now, now, 0)
            )
            result = self.conn.execSQL("select last_insert_rowid() as id")
            response.id = int(result[0]["id"])
            response.success = True
            response.message = name
        except Exception as e:
            response.success = False
            response.message = f"Save path failed: {e}"
            self.get_logger().error(response.message)
        return response

    def get_path_callback(self, request, response):
        try:
            if request.id > 0:
                if request.map_id > 0:
                    result = self.conn.execSQL(
                        "select id, name, frame_id, point_list from path "
                        "where id=? and map_id=?", (request.id, request.map_id))
                else:
                    result = self.conn.execSQL(
                        "select id, name, frame_id, point_list from path where id=?",
                        (request.id,))
            elif request.name.strip():
                result = self.conn.execSQL(
                    "select id, name, frame_id, point_list from path "
                    "where map_id=? and name=? order by id desc limit 1",
                    (request.map_id, request.name.strip()))
            else:
                result = self.conn.execSQL(
                    "select id, name, frame_id, point_list from path "
                    "where map_id=? order by id desc limit 1", (request.map_id,))

            if not result:
                response.success = False
                response.message = "Path not found"
                return response

            item = result[0]
            response.id = int(item["id"])
            response.name = item["name"] or ""
            response.path = self.__point_list_to_path(
                item["frame_id"] or "map", json.loads(item["point_list"]))
            response.success = True
            response.message = "ok"
        except Exception as e:
            response.success = False
            response.message = f"Get path failed: {e}"
            self.get_logger().error(response.message)
        return response

    def delete_path_callback(self, request, response):
        try:
            path_id = request.id
            if path_id == 0:
                if not request.name.strip():
                    response.success = False
                    response.message = "Path id or name is required"
                    return response
                result = self.conn.execSQL(
                    "select id from path where map_id=? and name=? "
                    "order by id desc limit 1",
                    (request.map_id, request.name.strip()))
                if not result:
                    response.success = False
                    response.message = "Path not found"
                    return response
                path_id = int(result[0]["id"])

            if request.map_id > 0:
                result = self.conn.execSQL(
                    "select 1 from path where id=? and map_id=?",
                    (path_id, request.map_id))
            else:
                result = self.conn.execSQL(
                    "select 1 from path where id=?", (path_id,))
            if not result:
                response.success = False
                response.message = "Path not found"
                return response

            self.conn.execSQL("delete from path where id=?", (path_id,))
            response.success = True
            response.message = f"Deleted path {path_id}"
        except Exception as e:
            response.success = False
            response.message = f"Delete path failed: {e}"
            self.get_logger().error(response.message)
        return response

    def get_path_list_callback(self, request, response):
        try:
            sql_get_path_list = "select id, map_id, name, frame_id, point_list from path where map_id=? order by id"
            result = self.conn.execSQL(sql_get_path_list, (request.map_id,))
            response.success = True
            for item in result:
                record = PathRecord()
                record.id = int(item["id"])
                record.name = item["name"] or ""
                record.map_id = int(item["map_id"])
                record.path = self.__point_list_to_path(
                    item["frame_id"] or "map", json.loads(item["point_list"]))
                response.path_list.append(record)
            response.message = "ok" if len(result) > 0 else "no path"
        except Exception as e:
            print(e)
            response.success = False
            response.message = f"Get path list failed: {e}"
        return response

    def add_data_callback(self, request, response):
        # print("add_data in") # debug print
        map_id = request.map_id
        try:
            sql_add_data = f"insert into {request.data_type}(map_id, point_list, frame_id, create_timestamp, edit_timestamp, creator_id) values (?, ?, ?, ?, ?, ?)"
            now = int(time.time())
            point_list = request.data
            print(f"request.data {request.data} type {type(request.data)}")
            print(f"request.frame_id {request.frame_id} type {type(request.frame_id)}")
            self.conn.execSQL(sql_add_data, (map_id, point_list, request.frame_id, now, now, 0))
            # print(4)
            response.success = True
            # print("add_data ok") # debug print
            response.message = "ok"
        except Exception as e:
            # print("add_data error") # debug print
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
            response.message = "error"
        return response

    def delete_data_callback(self, request, response):
        #print("delete_data in") # debug print
        data_id = (request.id,)
        try:
            if request.data_type == "map":
                #print("delete_data in map") # debug print
                # 如果是删除 map，则同步删除map对应的其他数据
                sql_get_map_file = "select file_path from map where id=?"
                result = self.conn.execSQL(sql_get_map_file, data_id)
                if len(result):
                    # 删除地图对应的定位点记录
                    sql_delete_waypoint = "delete from waypoint where map_id=?"
                    self.conn.execSQL(sql_delete_waypoint, data_id)

                    sql_delete_point = "delete from waypoint_node where map_id=?"
                    self.conn.execSQL(sql_delete_point, data_id)

                    # 删除地图对应的录制路径记录
                    sql_delete_path = "delete from path where map_id=?"
                    self.conn.execSQL(sql_delete_path, data_id)

                    #print("delete_data 1") # debug print
                    # 删除地图对应的禁行线记录
                    sql_delete_forbidden = "delete from forbidden where map_id=?"
                    self.conn.execSQL(sql_delete_forbidden, data_id)
                    #print("delete_data 2") # debug print

                    sql_delete_current_map = "delete from current_map where id=?"
                    self.conn.execSQL(sql_delete_current_map, data_id)
                    #print("delete_data 3") # debug print

                    # 删除文件系统里对应地图文件
                    rm_cmd = f"rm -f {result[0]['file_path']}*"
                    print(rm_cmd)
                    os.system(rm_cmd)

            sql_delete_data = f"delete from {request.data_type} where id=?"
            self.conn.execSQL(sql_delete_data, data_id)
            response.success = True
            response.message = "ok"
            #print("delete_data ok") # debug print
        except Exception as e:
            #print("delete_data error") # debug print
            print(e)
            response.success = False
            response.message = "error"
        return response

    def update_data_callback(self, request, response):
        #print("update_data in") # debug print
        try:
            sql_get_data = f"select 1 from {request.data_type} where id=?"
            result = self.conn.execSQL(sql_get_data, (request.id,))
            response.success = len(result) > 0
            if response.success:
                data = json.loads(request.data)
                sql_keys = ["edit_timestamp=?"]
                sql_values = [int(time.time())]
                print(f"data {data}")
                for k, v in data.items():
                    sql_keys.append(f"{k}=?")
                    sql_values.append(v)
                    print(f"k {k}, v {v}, type(v) {type(v)}")
                sql_values.append(request.id)  # id 这个一定要放在更新值列表之后因为是最后作为 where 子句的条件存在
                print(f"sql_values {sql_values}")
                update_data_str = ",".join(sql_keys)  # 将字段更新列表拼接成字符串
                sql_update_data = f"update {request.data_type} set {update_data_str} where id=?"
                print(f"sql_update_data {sql_update_data}")

                self.conn.execSQL(sql_update_data, sql_values)
                response.message = "ok"
                #print("update_data ok") # debug print
            else:
                #print("update_data no data") # debug print
                response.message = "data not found"
        except Exception as e:
            #print("update_data error") # debug print
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
            response.message = "error"
        return response
    def get_data_list_callback(self, request, response):
        #print("get_data_list in") # debug print
        map_id = (request.map_id, 0)
        try:
            sql_get_data_list = f"select id, frame_id, point_list from {request.data_type} where map_id=? and creator_id=?"
            result = self.conn.execSQL(sql_get_data_list, map_id)
            response.success = True
            if len(result) > 0:
                # print("get_data_list ok") # debug print
                response.message = json.dumps(result)
            else:
                #print("get_data_list no data") # debug print
                response.message = json.dumps([])
        except Exception as e:
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
            response.message = "error"
            #print("get_data_list error") # debug print
        return response

    def get_forbidden_callback(self, request, response):
        data_id = (request.map_id,)
        sql_get_data = f"select id, frame_id, point_list from forbidden where map_id=?"
        print(f"get_forbidden_callback cmd: {sql_get_data}")
        try:
            result = self.conn.execSQL(sql_get_data, data_id)
            response.success = True
            if len(result) > 0:
                print(f"get_forbidden_callback ok {result} type of result {type(result)}")
                for forbidden_item in result:
                    # 防止地图的禁止线数据又错误的空字符串的情况，所以增加一个检查，避免在转换json对象时出错导致失败
                    if len(forbidden_item['point_list']) == 0:
                        continue
                    pl = json.loads(forbidden_item['point_list'])
                    print(f"pl is {pl}")

                    if isinstance(pl, list) and len(pl):
                        response.lines = self.__point_list_to_forbiddenlines(pl)
                        response.message = "success"
                        print("get_forbidden_callback done")
                        break
            else:
                print("get_forbidden_callback no data") # debug print
                response.message = "get_forbidden_callback no data"  # "forbidden not found"
        except Exception as e:
            print("get_forbidden_callback error") # debug print
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
            response.message = "error" + str(e)

        return response

    def get_current_forbidden(self, request, response):
        try:
            sql_get_current_map = "select id from current_map"
            result = self.conn.execSQL(sql_get_current_map)
            if len(result) > 0:
                map_id = (result[0].get("id", 0), )
                sql_get_current_forbidden = "select id, frame_id, point_list from forbidden where map_id=?"
                print(f"get_current_forbidden_callback cmd: {sql_get_current_forbidden}, map_id={map_id}")

                result = self.conn.execSQL(sql_get_current_forbidden, map_id)
                response.success = len(result) > 0
                if response.success:
                    print(f"get_current_forbidden_callback ok {result} type of result {type(result)}")
                    for forbidden_item in result:
                        # 防止地图的禁止线数据又错误的空字符串的情况，所以增加一个检查，避免在转换json对象时出错导致失败
                        if len(forbidden_item['point_list']) == 0:
                            continue
                        pl = json.loads(forbidden_item['point_list'])
                        print(f"pl is {pl}")

                        if isinstance(pl, list) and len(pl):
                            response.message = self.__point_list_to_forbiddenlines(pl)
                            print("get_forbidden_callback done")
                            break
                else:
                    print("get_current_forbidden_callback no data") # debug print
                    response.message = []  # "forbidden not found"
            else:
                raise Exception("current map not set")

        except Exception as e:
            print("get_current_forbidden error") # debug print
            # todo: 记录详细错误信息到日志
            print(e)
            response.success = False
            response.message = []

        return response

    def get_point_callback(self, request, response):
        #print("get_point in") # debug print
        data_id = (request.id,)
        sql_get_data = f"select id, frame_id, point_list from {request.data_type} where id=?"
        try:
            result = self.conn.execSQL(sql_get_data, data_id)
            response.success = len(result) > 0
            if response.success:
                # print("get_point ok") # debug print
                _ = result[0]
                msg = AidPose()
                msg.header.frame_id = _["frame_id"]
                msg.header.stamp = self.get_clock().now().to_msg()
                point_list = json.loads(_["point_list"])
                position = point_list["position"]
                msg.pose.position.x = float(position["x"])
                msg.pose.position.y = float(position["y"])
                msg.pose.position.z = float(position["z"])
                orientation = point_list["orientation"]
                msg.pose.orientation.x = float(orientation["x"])
                msg.pose.orientation.y = float(orientation["y"])
                msg.pose.orientation.z = float(orientation["z"])
                msg.pose.orientation.w = float(orientation["w"])
                msg.name = str(point_list["name"])
                response.message = msg
            else:
                #print("get_point no point") # debug print
                response.message = AidPose()  # "waypoint not found"
        except Exception as e:
            #print("get_point error") # debug print
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
            response.message = AidPose()

        return response
    
    def update_point_callback(self, request, response):
        #print("update_data in") # debug print
        try:
            sql_get_data = f"select 1 from {request.data_type} where id=?"
            result = self.conn.execSQL(sql_get_data, (request.id,))
            response.success = len(result) > 0
            if response.success:
                data = json.loads(request.data)
                sql_keys = ["edit_timestamp=?,point_list=?"]
                sql_values = [int(time.time())]
                sql_values.append(request.data)
                sql_values.append(request.id)  # id 这个一定要放在更新值列表之后因为是最后作为 where 子句的条件存在
                print(f"sql_values {sql_values}")
                update_data_str = ",".join(sql_keys)  # 将字段更新列表拼接成字符串
                sql_update_data = f"update {request.data_type} set {update_data_str} where id=?"
                print(f"sql_update_data {sql_update_data}")

                self.conn.execSQL(sql_update_data, sql_values)
                response.message = "ok"
                #print("update_data ok") # debug print
            else:
                #print("update_data no data") # debug print
                response.message = "data not found"
        except Exception as e:
            #print("update_data error") # debug print
            # todo: 记录详细错误信息到日志
            print(e)

            response.success = False
            response.message = "error"
        return response

    def run(self):
        try:
            rclpy.spin(self)
        except KeyboardInterrupt:
            pass
        except ExternalShutdownException:
            # 外部(进程组/launch)已触发 shutdown，属正常退出
            pass
        finally:
            if rclpy.ok():
                rclpy.shutdown()

    def __map_pgm_to_grid(self, map_file_path: str, msg: OccupancyGrid):
        with open(map_file_path, "r", encoding="utf-8") as f:
            map_yaml_data = yaml.load(f, Loader=yaml.FullLoader)

        print(f"map_yaml_data\n{map_yaml_data}")

        map_img_file_path = map_yaml_data.get("image", "")
        if not os.path.isabs(map_img_file_path):
            map_img_file_path = os.path.join(os.path.dirname(map_file_path), map_img_file_path)
        print(f"abs map_img_file_path: {map_img_file_path}")
        # 读取pgm文件
        np_array2d = cv2.imread(map_img_file_path, -1)

        # Convert 2D numpy array to grayscale image
        img = cv2.cvtColor(np_array2d, cv2.COLOR_BGRA2BGR)
        

        img[np.where((img == [205, 205, 205]).all(axis=2))] = [170, 108, 82]
        img[np.where((img == [254, 254, 254]).all(axis=2))] = [200, 145, 127]

        # Convert image to JPEG format
        retval, buffer = cv2.imencode(".webp", img)
        jpeg_data = buffer.tobytes()

        # Convert JPEG data to base64 format
        base64_data = base64.b64encode(jpeg_data)

        # Convert base64_data to sequence of int8
        int_array = np.frombuffer(base64_data, dtype=np.uint8)

        # Create new OccupancyGrid message
        msg.header.frame_id = map_yaml_data.get("frame_id", "map")
        msg.header.stamp = self.get_clock().now().to_msg()
        info = MapMetaData()
        info.map_load_time = msg.header.stamp
        info.resolution = map_yaml_data.get("resolution", 0.0)
        if len(img.shape) == 3:
            height, width, channels = img.shape
        else:
            height, width = img.shape
        info.width = width
        info.height = height
        origin = Pose()
        orientation = Quaternion()
        orientation.w = float(math.sin(map_yaml_data.get("origin")[2] / 2))
        orientation.x = 0.0
        orientation.y = 0.0
        orientation.z = float(math.sin(map_yaml_data.get("origin")[2] / 2))
        origin.orientation = orientation
        position = Point()
        position.x = float(map_yaml_data.get("origin")[0])
        position.y = float(map_yaml_data.get("origin")[1])
        # position.z = map_yaml_data.get("origin")[2] # 暂时写死为0.0
        position.z = 0.0
        origin.position = position
        info.origin = origin
        msg.info = info
        # Convert int8 numpy array to Python list
        msg.data = int_array.tolist()
        return msg

    def __point_list_to_path(self, frame_id: str, point_list: list):
        msg = Path()
        msg.header.frame_id = frame_id or "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        if not isinstance(point_list, list):
            return msg
        for point in point_list:
            if not isinstance(point, dict):
                continue
            pose = PoseStamped()
            pose.header.frame_id = frame_id or "map"
            pose.header.stamp = msg.header.stamp
            pos = point.get("position", point)
            if isinstance(pos, dict):
                try:
                    pose.pose.position.x = float(pos.get("x", 0.0) or 0.0)
                    pose.pose.position.y = float(pos.get("y", 0.0) or 0.0)
                    pose.pose.position.z = float(pos.get("z", 0.0) or 0.0)
                except (ValueError, TypeError):
                    pass
            ori = point.get("orientation")
            if isinstance(ori, dict):
                try:
                    pose.pose.orientation.x = float(ori.get("x", 0.0) or 0.0)
                    pose.pose.orientation.y = float(ori.get("y", 0.0) or 0.0)
                    pose.pose.orientation.z = float(ori.get("z", 0.0) or 0.0)
                    pose.pose.orientation.w = float(ori.get("w", 1.0) or 1.0)
                except (ValueError, TypeError):
                    pose.pose.orientation.w = 1.0
            else:
                pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        return msg

    def __path_to_point_list(self, path: Path):
        point_list = []
        for pose in path.poses:
            point = {
                "position": {
                    "x": pose.pose.position.x,
                    "y": pose.pose.position.y,
                    "z": pose.pose.position.z
                },
                "orientation": {
                    "x": pose.pose.orientation.x,
                    "y": pose.pose.orientation.y,
                    "z": pose.pose.orientation.z,
                    "w": pose.pose.orientation.w
                }
            }
            point_list.append(point)
        return point_list

    def __point_list_to_forbiddenlines(self, point_list: list):
        msg = []
        for point_pair in point_list:
            forbiddenline = ForbiddenLine()
            start = point_pair["start"]
            end = point_pair["end"]
            forbiddenline.start.x = float(start['x'])
            forbiddenline.start.y = float(start['y'])
            forbiddenline.start.z = float(start['z'])
            forbiddenline.end.x = float(end['x'])
            forbiddenline.end.y = float(end['y'])
            forbiddenline.end.z = float(end['z'])
            msg.append(forbiddenline)
        return msg

    def __forbiddenlines_to_point_list(self, forbiddenlines: list):
        point_list = []
        for forbiddenline in forbiddenlines:
            item = {
                "start": {"x": 0.0, "y":0.0, "z":0.0},
                "end": {"x": 0.0, "y":0.0, "z":0.0}
            }
            item["start"]["x"] = float(forbiddenline.start.x)
            item["start"]["y"] = float(forbiddenline.start.y)
            item["start"]["z"] = float(forbiddenline.start.z)
            item["end"]["x"] = float(forbiddenline.end.x)
            item["end"]["y"] = float(forbiddenline.end.y)
            item["end"]["z"] = float(forbiddenline.end.z)
            point_list.append(item)
        return point_list


def main():
    rclpy.init()
    node = MapManagerNode()
    node.run()


if __name__ == "__main__":
    main()
