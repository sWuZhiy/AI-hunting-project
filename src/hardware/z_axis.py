import serial
import time
import threading
import logging
import struct

# 配置日志
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger("ZAxisController")

class ZAxisController:
    def __init__(self):
        self.ser = None
        self.is_connected = False
        self.z_pos = 0.0  # 当前位置(mm)
        self.speed = 50  # 默认速度 (0-100)
        self.port = "COM4"  # 默认串口
        self._step_size = 0.1  # 默认单步步长(mm)
        self._stop_requested = False  # 停止标志
        self._moving = False  # 移动状态标志
        self._move_thread = None  # 移动控制线程
        self._move_direction = None  # 当前移动方向
        self._position_lock = threading.Lock()  # 位置更新锁
        
        # 指令常量
        self.CMD_UP = [0xFF, 0x01, 0x00, 0x08, 0x00]
        self.CMD_DOWN = [0xFF, 0x01, 0x00, 0x10, 0x00]
        self.CMD_STOP = [0xFF, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]
        self.CMD_SEEK_ZERO = [0xFF, 0x01, 0x00, 0x09, 0x00, 0x04, 0x00]
        self.CMD_GET_POSITION = [0xFF, 0x01, 0x00, 0x5B, 0x00, 0x00, 0x00]
        self.CMD_MOVE_TO_ABS = [0xFF, 0x01, 0x4D]  # + [H, M, L] + [校验]

    def connect(self, port: str = "COM4", baudrate: int = 9600) -> bool:
        """连接Z轴控制器"""
        if self.is_connected:
            self.close()
            
        try:
            self.ser = serial.Serial(
                port, 
                baudrate, 
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.5,
                write_timeout=0.5
            )
            time.sleep(0.5)
            self.is_connected = True
            self.port = port
            logger.info(f"Z轴控制器已连接到 {port}")
            
            # 初始位置查询
            self.update_position()
            
            return True
        except Exception as e:
            logger.error(f"Z轴连接失败: {e}")
            self.is_connected = False
            return False

    def close(self):
        """关闭连接"""
        if self.is_connected and self.ser:
            self.stop()  # 确保停止所有移动
            try:
                self.ser.close()
            except:
                pass
            self.is_connected = False
            logger.info("Z轴连接已关闭")

    def _calculate_checksum(self, data):
        """计算校验和: 从第2位开始到第6位,5个字节的和，取低8位"""
        if len(data) < 6:
            return 0
        return sum(data[1:6]) & 0xFF

    def _send_command(self, command_bytes, retries=3):
        """发送命令到Z轴控制器 - 带重试机制"""
        if not self.is_connected:
            logger.warning("发送命令失败: Z轴未连接")
            return False
            
        # 确保命令有7个字节
        if len(command_bytes) != 7:
            logger.error(f"命令长度错误: 需要7字节, 实际{len(command_bytes)}字节")
            return False
        
        # 计算校验和并设置
        command_bytes[6] = self._calculate_checksum(command_bytes)
        
        logger.debug(f"发送命令: {bytes(command_bytes).hex(' ')}")
        
        for attempt in range(retries):
            try:
                # 清空输入缓冲区
                self.ser.reset_input_buffer()
                
                # 发送命令
                self.ser.write(bytearray(command_bytes))
                
                # 等待响应（根据协议可能需要）
                time.sleep(0.05)
                
                return True
            except serial.SerialTimeoutException:
                logger.warning(f"发送超时 (尝试 {attempt+1}/{retries})")
                if attempt < retries - 1:
                    time.sleep(0.1)
            except serial.SerialException as e:
                logger.error(f"串口错误: {e}")
                return False
            except Exception as e:
                logger.error(f"发送命令异常: {e}")
                return False
        
        logger.error(f"发送命令失败: 重试{retries}次后仍失败")
        return False

    def set_speed(self, speed: int):
        """设置Z轴速度（0-100）"""
        if not self.is_connected:
            logger.warning("设置速度失败: Z轴未连接")
            return
            
        if 0 <= speed <= 100:
            self.speed = speed
            logger.info(f"Z轴速度设置为: {speed}")
        else:
            logger.warning(f"无效的速度值: {speed}, 必须在0-100之间")

    def set_step_size(self, step_mm: float):
        """设置单步步长(mm)"""
        if step_mm > 0:
            self._step_size = step_mm
            logger.info(f"单步步长设置为: {step_mm}mm")
        else:
            logger.warning(f"无效的步长值: {step_mm}, 必须大于0")

    def move_up(self):
        """Z轴连续上升"""
        return self._start_continuous_move('up')

    def move_down(self):
        """Z轴连续下降"""
        return self._start_continuous_move('down')
    
    def step_up(self):
        """Z轴单步上升"""
        return self._do_single_step('up')
    
    def step_down(self):
        """Z轴单步下降"""
        return self._do_single_step('down')
    
    def _start_continuous_move(self, direction: str):
        """启动连续移动"""
        if self._move_thread and self._move_thread.is_alive():
            logger.warning("移动线程已在运行，无法启动新移动")
            return False
            
        self._stop_requested = False
        self._moving = True
        self._move_direction = direction
        
        self._move_thread = threading.Thread(
            target=self._continuous_move, 
            args=(direction,),
            daemon=True
        )
        self._move_thread.start()
        logger.info(f"启动{direction}连续移动")
        return True
    
    def _do_single_step(self, direction: str):
        """执行单步移动 - 基于时间的模拟"""
        if self._move_thread and self._move_thread.is_alive():
            logger.warning("移动线程已在运行，无法执行单步移动")
            return False
        
        try:
            # 使用设备指令直接控制单步移动
            if direction == 'up':
                command = self.CMD_UP.copy()
            else:  # down
                command = self.CMD_DOWN.copy()
            
            # 添加速度和校验和占位
            command.extend([self.speed, 0x00])
            
            if not self._send_command(command):
                logger.error("发送单步移动命令失败")
                return False
            
            # 根据步长计算持续时间 (经验值: 1mm约需1秒)
            duration = min(1.0, max(0.1, self._step_size))
            logger.debug(f"单步移动持续时间: {duration:.2f}秒")
            time.sleep(duration)
            
            # 发送停止命令
            self._send_command(self.CMD_STOP)
            
            # 更新位置
            self.update_position()
            
            logger.info(f"完成{direction}单步移动 {self._step_size}mm")
            return True
        except Exception as e:
            logger.error(f"单步移动失败: {str(e)}")
            return False
    
    def _continuous_move(self, direction):
        """连续移动实现"""
        logger.info(f"开始{direction}连续移动")
        
        try:
            while not self._stop_requested:
                # 创建移动命令
                if direction == 'up':
                    command = self.CMD_UP.copy()
                else:  # down
                    command = self.CMD_DOWN.copy()
                
                # 添加速度和校验和占位
                command.extend([self.speed, 0x00])
                
                if not self._send_command(command):
                    logger.error("发送移动命令失败，停止移动")
                    break
                
                # 更新位置 (不频繁更新，避免影响移动)
                if time.time() % 1 < 0.1:  # 每秒更新一次位置
                    self.update_position()
                
                # 更频繁的停止检查 (每50ms)
                for _ in range(5):
                    if self._stop_requested:
                        break
                    time.sleep(0.01)
            
            # 确保发送停止命令
            self._send_command(self.CMD_STOP)
            logger.info(f"{direction}连续移动已停止")
        except Exception as e:
            logger.error(f"连续移动发生异常: {str(e)}")
        finally:
            self._moving = False
            self.update_position()
    
    def stop(self):
        """停止Z轴运动"""
        if not self.is_connected:
            logger.warning("停止失败: Z轴未连接")
            return False
            
        logger.info("请求停止Z轴移动")
        self._stop_requested = True
        
        # 立即发送停止命令
        self._send_command(self.CMD_STOP)
        
        # 等待线程结束
        if self._move_thread and self._move_thread.is_alive():
            try:
                self._move_thread.join(timeout=0.5)
                if self._move_thread.is_alive():
                    logger.warning("移动线程未在超时时间内结束")
            except RuntimeError as e:
                logger.error(f"停止线程时出错: {str(e)}")
        
        # 重置状态
        self._moving = False
        self.update_position()
        return True

    def seek_zero(self):
        """设置当前位置为零点"""
        if not self.is_connected:
            logger.warning("标零失败: Z轴未连接")
            return False
            
        if self._send_command(self.CMD_SEEK_ZERO):
            with self._position_lock:
                self.z_pos = 0.0
            logger.info("当前位置已设置为零点")
            return True
        logger.error("发送标零命令失败")
        return False

    def home(self):
        """Z轴回零位"""
        # 使用绝对位置移动到零点
        return self.move_to_position(0.0)

    def move_to_position(self, target_pos_mm: float) -> bool:
        """移动到指定Z轴位置（毫米）"""
        if not self.is_connected:
            logger.warning("位置移动失败: Z轴未连接")
            return False
            
        # 转换为微米并取整
        target_pos_um = int(target_pos_mm * 1000)
        
        logger.info(f"请求移动到位置: {target_pos_mm}mm ({target_pos_um}μm)")
        
        # 转换为24位有符号整数表示
        if target_pos_um < 0:
            # 负数使用补码表示
            target_pos_um = (1 << 24) + target_pos_um
        
        # 提取三个字节
        h_byte = (target_pos_um >> 16) & 0xFF
        m_byte = (target_pos_um >> 8) & 0xFF
        l_byte = target_pos_um & 0xFF
        
        # 创建命令
        command = self.CMD_MOVE_TO_ABS.copy()
        command.extend([h_byte, m_byte, l_byte, 0x00])
        command[6] = self._calculate_checksum(command)
        
        if self._send_command(command):
            # 启动位置更新线程
            threading.Thread(
                target=self._wait_for_position_reached, 
                args=(target_pos_mm,),
                daemon=True
            ).start()
            return True
        return False
    
    def _wait_for_position_reached(self, target_pos):
        """等待到达目标位置"""
        start_time = time.time()
        timeout = 30.0  # 30秒超时
        tolerance = 0.01  # 位置公差(mm)
        
        logger.info(f"开始移动到位置: {target_pos}mm")
        
        while time.time() - start_time < timeout:
            # 检查停止请求
            if self._stop_requested:
                logger.info("移动被停止请求中断")
                break
                
            # 更新当前位置
            current_pos = self.update_position()
            
            # 检查是否到达目标位置
            if abs(current_pos - target_pos) < tolerance:
                logger.info(f"已到达目标位置: {target_pos}mm (当前: {current_pos}mm)")
                break
                
            time.sleep(0.1)
        else:
            logger.warning(f"移动到位置超时: {target_pos}mm (当前: {current_pos}mm)")
            self.stop()

    def get_position(self):
        """获取当前位置（毫米）"""
        return self.z_pos
    
    def update_position(self):
        """更新当前位置（内部使用）"""
        if not self.is_connected:
            return self.z_pos
            
        try:
            # 发送位置查询命令
            if not self._send_command(self.CMD_GET_POSITION):
                logger.error("发送位置查询命令失败")
                return self.z_pos
                
            # 读取响应
            response = self.ser.read(7)
            if len(response) < 7:
                logger.warning(f"位置响应长度不足: {len(response)}字节")
                return self.z_pos
                
            logger.debug(f"位置响应: {response.hex(' ')}")
                
            # 解析位置数据 (第4,5,6字节)
            h_byte = response[3]
            m_byte = response[4]
            l_byte = response[5]
            
            # 组合为24位整数
            pos_um = (h_byte << 16) | (m_byte << 8) | l_byte
            
            # 处理负数 (24位有符号整数)
            if pos_um & 0x800000:  # 检查符号位
                pos_um = pos_um - (1 << 24)
            
            new_pos = pos_um / 1000.0  # 转换为毫米
            
            with self._position_lock:
                if abs(new_pos - self.z_pos) > 0.001:  # 只记录显著变化
                    logger.debug(f"位置更新: {self.z_pos:.3f}mm -> {new_pos:.3f}mm")
                    self.z_pos = new_pos
                
            return new_pos
        except Exception as e:
            logger.error(f"读取位置失败: {e}")
            return self.z_pos

    def move_rel(self, distance_mm: float) -> bool:
        """相对移动指定距离（毫米） - 通过绝对位置实现"""
        if not self.is_connected:
            return False
            
        # 获取当前位置
        current_pos = self.update_position()
        target_pos = current_pos + distance_mm
        
        logger.info(f"相对移动: {distance_mm}mm (从 {current_pos}mm 到 {target_pos}mm)")
        return self.move_to_position(target_pos)

# 测试代码
if __name__ == "__main__":
    import time
    
    # 设置详细日志
    logger.setLevel(logging.DEBUG)
    ch = logging.StreamHandler()
    ch.setLevel(logging.DEBUG)
    formatter = logging.Formatter('%(asctime)s - %(name)s - %(levelname)s - %(message)s')
    ch.setFormatter(formatter)
    logger.addHandler(ch)
    
    logger.info("=== Z轴控制器测试 ===")
    
    z_axis = ZAxisController()
    
    # 连接Z轴
    if not z_axis.connect("COM4"):
        logger.error("无法连接Z轴，测试中止")
        exit(1)
    
    try:
        # 测试位置查询
        logger.info(f"初始位置: {z_axis.get_position():.3f}mm")
        
        # 测试标零
        logger.info("测试标零...")
        if z_axis.seek_zero():
            logger.info(f"标零后位置: {z_axis.get_position():.3f}mm")
        
        # 测试单步移动
        logger.info("测试单步上升...")
        z_axis.set_step_size(0.5)
        z_axis.step_up()
        time.sleep(1)
        logger.info(f"单步上升后位置: {z_axis.get_position():.3f}mm")
        
        logger.info("测试单步下降...")
        z_axis.step_down()
        time.sleep(1)
        logger.info(f"单步下降后位置: {z_axis.get_position():.3f}mm")
        
        # 测试连续移动
        logger.info("测试连续上升...")
        z_axis.set_speed(70)
        z_axis.move_up()
        time.sleep(2)
        logger.info("停止连续上升...")
        z_axis.stop()
        logger.info(f"连续上升后位置: {z_axis.get_position():.3f}mm")
        
        logger.info("测试连续下降...")
        z_axis.set_speed(60)
        z_axis.move_down()
        time.sleep(2)
        logger.info("停止连续下降...")
        z_axis.stop()
        logger.info(f"连续下降后位置: {z_axis.get_position():.3f}mm")
        
        # 测试绝对位置移动
        target_pos = 10.0
        logger.info(f"测试移动到位置 {target_pos}mm...")
        z_axis.move_to_position(target_pos)
        time.sleep(5)
        logger.info(f"移动后位置: {z_axis.get_position():.3f}mm")
        
        # 测试相对移动
        logger.info("测试相对移动...")
        z_axis.move_rel(-5.0)  # 向下移动5mm
        time.sleep(5)
        logger.info(f"相对移动后位置: {z_axis.get_position():.3f}mm")
        
        # 测试回零
        logger.info("测试回零...")
        z_axis.home()
        time.sleep(5)
        logger.info(f"回零后位置: {z_axis.get_position():.3f}mm")
        
    finally:
        # 确保停止所有移动并断开连接
        z_axis.stop()
        z_axis.close()
    
    logger.info("=== 测试完成 ===")