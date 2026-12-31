"""Shared legacy wheelleg pose sequence loading."""

import os

import yaml


class WheellegPoseSequences:
    def _load_pose_sequences(self) -> dict[str, list[list[float]]]:
        """legacy WheellegController/poses.yaml을 읽어 모드별 포즈 시퀀스를 만든다."""
        candidates = [
            os.path.join(os.path.dirname(__file__), 'WheellegController', 'poses.yaml'),
        ]
        # symlink/개발환경 fallback (src/build 경로 차이 대응)
        data = {}
        used_path = None
        for poses_path in candidates:
            try:
                if not os.path.exists(poses_path):
                    continue
                with open(poses_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                used_path = poses_path
                break
            except Exception:  # noqa: BLE001
                continue
        if used_path is None:
            self.get_logger().warn(f'poses.yaml not found, using fallback sequences. candidates={candidates}')
            data = {}
        else:
            self.get_logger().info(f'Loaded pose sequences: {used_path}')

        sequences: dict[str, list[list[float]]] = {}
        if isinstance(data, dict):
            for group_name, poses in data.items():
                seq: list[list[float]] = []
                if not isinstance(poses, list):
                    continue
                for pose_item in poses:
                    if not isinstance(pose_item, dict):
                        continue
                    # 각 항목은 {"pose1": [...]} 형태
                    for _, values in pose_item.items():
                        if isinstance(values, list):
                            try:
                                nums = [float(v) for v in values]
                            except Exception:
                                continue
                            if len(nums) >= len(self._motor_names):
                                seq.append(nums[:len(self._motor_names)])
                if seq:
                    sequences[str(group_name)] = seq

        # alias / explicit modes (UI/robot_control_node 명령명 호환)
        # - horizontal: 일반 주행/기본 수평 자세 (hip yaw 0)
        # - vertical  : 장애물/수직 자세 전환 (hip yaw 90deg, posture1 시퀀스)
        # posture1: [hip0,tucked] -> [hip90,tucked]  (수평->수직)
        # posture2: [hip90,tucked] -> [hip0,tucked]  (수직->수평)
        if 'posture1' in sequences:
            sequences.setdefault('vertical', [list(p) for p in sequences['posture1']])
        if 'posture2' in sequences:
            sequences.setdefault('horizontal', [list(p) for p in sequences['posture2']])
        # UI 'Ascending' 버튼은 legacy에서 vertical 계열로 매핑되어 들어오므로
        # ascending 명령도 별도 지원(있으면 ascending_mode 사용)
        if 'ascending_mode' in sequences:
            sequences.setdefault('ascending', [list(p) for p in sequences['ascending_mode']])

        aliases = {
            'posture_1': 'posture1',
            'posture_2': 'posture2',
        }
        for alias, src in aliases.items():
            if src in sequences and alias not in sequences:
                sequences[alias] = [list(p) for p in sequences[src]]

        # 최소 fallback (poses.yaml 누락 시에도 동작)
        sequences.setdefault('stand', [[0.0, -150.0, -110.0, 0.0, 150.0, 110.0, 0.0, 150.0, 110.0, 0.0, -150.0, -110.0]])
        sequences.setdefault('land',  [list(self._default_leg_positions)])
        # fallback: posture yaml이 없을 때 horizontal/vertical 최소 동작
        sequences.setdefault('vertical', [[-90.0, -45.42325122, -84.89565931,
                                            90.0,  45.42325122,  84.89565931,
                                            90.0,  45.42325122,  84.89565931,
                                           -90.0, -45.42325122, -84.89565931]])
        sequences.setdefault('horizontal', [[0.0, -45.42325122, -84.89565931,
                                             0.0,  45.42325122,  84.89565931,
                                             0.0,  45.42325122,  84.89565931,
                                             0.0, -45.42325122, -84.89565931]])
        # default: 현재 pose -> stand의 마지막 pose로 바로 이동 (yaml의 default는 무시)
        sequences['default'] = [list(sequences['stand'][-1])]
        return sequences

    def _get_pose_sequence(self, mode: str) -> list[list[float]]:
        mode = (mode or '').strip().lower()
        if not mode:
            return []
        seq = self._pose_sequences.get(mode)
        if seq:
            return [list(p) for p in seq]
        # legacy 명령명 일부 호환
        if mode in ('default_f',):
            return [list(p) for p in self._pose_sequences.get('stand', [])]
        return []
