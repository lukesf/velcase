#!/usr/bin/env python3
"""
UDP Drone Control Application with Multi-Format Message Protocol
Supports both variable-length and fixed-length packet formats
"""

import socket
import threading
import time
import struct
import pygame
import numpy as np
from pynput import keyboard
import sys
from enum import IntEnum
from io import BytesIO

class MessageType(IntEnum):
    """Message type identifiers"""
    HEARTBEAT = 0x01
    COMMAND = 0x0a
    STATUS = 0x0b
    VIDEO_FRAME = 0x03

class DroneMessage:
    """Base structure for drone messages"""
    HEADER_ID = 0x6363
    COMMON_HEADER_FORMAT = '<HBH'  # header_id(2), type(1), counter(2) - little endian
    COMMON_HEADER_SIZE = struct.calcsize(COMMON_HEADER_FORMAT)
    
    def __init__(self, msg_type, counter):
        self.msg_type = msg_type
        self.counter = counter
    
    def pack_header(self):
        """Pack common header"""
        return struct.pack(
            self.COMMON_HEADER_FORMAT,
            self.HEADER_ID,
            self.msg_type,
            self.counter
        )
    
    @staticmethod
    def unpack_header(data):
        """Unpack common header and validate"""
        if len(data) < DroneMessage.COMMON_HEADER_SIZE:
            raise ValueError("Data too short for header")
        
        header_id, msg_type, counter = struct.unpack(
            DroneMessage.COMMON_HEADER_FORMAT,
            data[:DroneMessage.COMMON_HEADER_SIZE]
        )
        
        if header_id != DroneMessage.HEADER_ID:
            raise ValueError(f"Invalid header ID: 0x{header_id:04x}, expected 0x{DroneMessage.HEADER_ID:04x}")
        
        return msg_type, counter, data[DroneMessage.COMMON_HEADER_SIZE:]
    

class VariableLengthMessage(DroneMessage):
    """Variable length message format with length field"""
    LENGTH_FORMAT = '<H'  # length(2) - little endian
    LENGTH_SIZE = struct.calcsize(LENGTH_FORMAT)
    
    def __init__(self, msg_type, counter, data=b''):
        super().__init__(msg_type, counter)
        self.data = data if isinstance(data, bytes) else data.encode('utf-8')
    
    def pack(self):
        """Pack variable length message"""
        header = self.pack_header()
        length = struct.pack(self.LENGTH_FORMAT, len(self.data))
        return header + length + self.data
    
    @staticmethod
    def unpack(msg_type, counter, remaining_data):
        """Unpack variable length message"""
        if len(remaining_data) < VariableLengthMessage.LENGTH_SIZE:
            raise ValueError("Data too short for length field")
        
        data_length, = struct.unpack(
            VariableLengthMessage.LENGTH_FORMAT,
            remaining_data[:VariableLengthMessage.LENGTH_SIZE]
        )
        
        payload_start = VariableLengthMessage.LENGTH_SIZE
        payload_end = payload_start + data_length
        
        #if len(remaining_data) < payload_end:
        #    raise ValueError(f"Expected {data_length} bytes, got {len(remaining_data) - payload_start}")
        
        payload = remaining_data[payload_start:payload_end]
        return VariableLengthMessage(msg_type, counter, payload)

class FixedLengthMessage(DroneMessage):
    """Fixed length message format (no length field)"""
    
    def __init__(self, msg_type, counter, data=b''):
        super().__init__(msg_type, counter)
        self.data = data if isinstance(data, bytes) else data
    
    def pack(self):
        """Pack fixed length message"""
        header = self.pack_header()
        return header + self.data
    
    @staticmethod
    def unpack(msg_type, counter, remaining_data, expected_length):
        """Unpack fixed length message"""
        if len(remaining_data) != expected_length:
            raise ValueError(f"Fixed Expected {expected_length} bytes, got {len(remaining_data)}")
        
        return FixedLengthMessage(msg_type, counter, remaining_data)

class HeartbeatMessage(FixedLengthMessage):
    # Fixed format: 0x6363 01 0000 0000 
    # Reply D:6363 01 0100630056656c636173652d533130312d3233313133340000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000200000000009700000001020116021002000000000000000000000000000000000000
    # mydata = 2 bytes
    FORMAT = '<H'
    SIZE = struct.calcsize(FORMAT)
    
    def __init__(self, counter=0, mydata=0):
        data = struct.pack(self.FORMAT, mydata)
        super().__init__(MessageType.HEARTBEAT, counter, data)
        self.mydata = mydata

class CommandMessage(FixedLengthMessage):
    # Command: 6363 0a 0000 1400 6614 80 80 80 80 00 08 00 00 00 00 00 00 00 00 00 00 08 99
    #  mydata = b'\x66\x14\x80\x80\x80\x80\x00\x08\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x08\x99'
    #  mydata = b'\x80\x80\x80\x80\x00\x08\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00'
    #
    SUBPKT_FORMAT = '<4BB11s'
    myctrl_x = 0x80
    myctrl_y = 0x80
    myctrl_z = 0x80
    myctrl_w = 0x80
    mymode = 0x00
    myunknown = b'\x08\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00'
    SUBPKT_SIZE = struct.calcsize(SUBPKT_FORMAT)

    FORMAT = '<HH16sBB'
    mylen = 20
    myid = 0x1466
    mychk = 0x80
    myend = 0x99
    SIZE = struct.calcsize(FORMAT)

    def __init__(self, cmd, counter=0):
        # Scale -1.0 to 1.0 into 1 to 255
        x=128 + int(cmd['x'] * 127.0) 
        y=128 + int(cmd['y'] * 127.0) 
        z=128 + int(cmd['z'] * 127.0) 
        w=128 + int(cmd['yaw'] * 127.0)       
        mode=cmd['mode']
        subpkt_data = struct.pack(self.SUBPKT_FORMAT, y, x, z, w, mode,
                           self.myunknown)
        chksum = self.calculate_checksum(subpkt_data)
        data = struct.pack(self.FORMAT, self.mylen, self.myid, subpkt_data, chksum, self.myend)
        super().__init__(MessageType.COMMAND, counter, data)

    @staticmethod
    def calculate_checksum(bytes_data):
        """Calculate simple checksum (XOR of all bytes modulo 0xFF)"""
        byte_sum=0
        for byte in bytes_data:
            byte_sum ^= byte
        return (byte_sum % 0xFF)


class PositionMessage(FixedLengthMessage):
    """Fixed format: x(4), y(4), z(4), timestamp(4) - all floats"""
    FORMAT = '<ffff'
    SIZE = struct.calcsize(FORMAT)
    
    def __init__(self, counter, x=0.0, y=0.0, z=0.0, timestamp=0.0):
        data = struct.pack(self.FORMAT, x, y, z, timestamp)
        super().__init__(MessageType.POSITION, counter, data)
        self.x = x
        self.y = y
        self.z = z
        self.timestamp = timestamp
    
    @staticmethod
    def unpack(counter, data):
        """Unpack position message"""
        if len(data) != PositionMessage.SIZE:
            raise ValueError(f"Invalid position data size: {len(data)}")
        
        x, y, z, timestamp = struct.unpack(PositionMessage.FORMAT, data)
        return PositionMessage(counter, x, y, z, timestamp)


class MessageParser:
    """Parser to handle multiple message formats"""
    
    # Define which message types use which format
    VARIABLE_LENGTH_TYPES = {
        MessageType.VIDEO_FRAME,
        MessageType.HEARTBEAT,
        MessageType.STATUS
    }
    
    FIXED_LENGTH_TYPES = {
        #MessageType.COMMAND: CommandMessage,
        #MessageType.STATUS: StatusMessage,
        #MessageType.POSITION: PositionMessage
    }
    
    @staticmethod
    def parse(data):
        """Parse incoming message and return appropriate message object"""
        # Unpack common header
        msg_type, counter, remaining = DroneMessage.unpack_header(data)
        
        # Determine message format and parse accordingly
        if msg_type in MessageParser.VARIABLE_LENGTH_TYPES:
            return VariableLengthMessage.unpack(msg_type, counter, remaining)
        
        elif msg_type in MessageParser.FIXED_LENGTH_TYPES:
            message_class = MessageParser.FIXED_LENGTH_TYPES[msg_type]
            return message_class.unpack(counter, remaining)
        
        else:
            raise ValueError(f"Unknown message type: {msg_type}")

class DroneController:
    def __init__(self, 
                 command_host='192.168.0.1', 
                 command_port=4000,
                 listen_host='192.168.0.2',
                 listen_port=56347):
        """
        Initialize drone controller
        
        Args:
            command_host: IP address to send commands to
            command_port: Port to send commands to
            listen_host: Local IP to bind for receiving messages
            listen_port: Port to receive all messages
        """
        # Command socket (sending)
        #self.command_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_address = (command_host, command_port)
        
        # Listen socket (receiving all messages)
        self.listen_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.listen_socket.bind((listen_host, listen_port))
        self.listen_socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024*1024)
        
        # State variables
        self.running = True
        self.pressed_keys = set()
        self.send_counter = 0
        self.recv_counter = {}  # Track counters per message type
        
        # Telemetry data
        self.command = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0, 'mode': 0}
        self.position = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        self.attitude = {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
        self.battery = {'voltage': 0.0, 'current': 0.0, 'percentage': 0}
        self.telemetry_lock = threading.Lock()
        
        # Pygame setup
        pygame.init()
        self.screen_width = 1200
        self.screen_height = 720
        self.screen = pygame.display.set_mode((self.screen_width, self.screen_height))
        pygame.display.set_caption('Drone Control - Video Feed & Telemetry')
        self.clock = pygame.time.Clock()
        self.font = pygame.font.Font(None, 24)
        self.small_font = pygame.font.Font(None, 18)
        
        # Video frame buffer
        self.img_buff =b''
        self.current_frame = None
        self.frame_lock = threading.Lock()
        self.frame_count = 0
        self.last_frame_time = time.time()
        self.fps = 0
        
        # Statistics
        self.stats = {
            'total_received': 0,
            'total_sent': 0,
            'parse_errors': 0,
        }
        
        # Threads
        self.command_thread = None
        self.listen_thread = None
        
        print(f"Drone Controller initialized")
        print(f"Sending commands to: {command_host}:{command_port}")
        print(f"Listening on: {listen_host}:{listen_port}")
        print(f"Header ID: 0x{DroneMessage.HEADER_ID:04x}")
    
    def send_variable_message(self, msg_type, data):
        """Send a variable length message"""
        try:
            message = VariableLengthMessage(msg_type, self.send_counter, data)
            packed = message.pack()
            self.listen_socket.sendto(packed, self.command_address)
            
            msg_type_name = MessageType(msg_type).name
            data_str = data.decode('utf-8') if isinstance(data, bytes) else str(data)
            #print(f"Sent [{msg_type_name}] #{self.send_counter}: {data_str[:50]}")
            
            self.send_counter = (self.send_counter + 1) % 65536
            self.stats['total_sent'] += 1
        except Exception as e:
            print(f"Error sending message: {e}")
    
    def send_fixed_message(self, message_obj):
        """Send a fixed length message"""
        try:
            packed = message_obj.pack()
            #print(f"Fixed MSG: {packed.hex()}")
            self.listen_socket.sendto(packed, self.command_address)
            
            msg_type_name = MessageType(message_obj.msg_type).name
            #print(f"Sent [{msg_type_name}] #{message_obj.counter}")
            
            self.send_counter = (self.send_counter + 1) % 65536
            self.stats['total_sent'] += 1
        except Exception as e:
            print(f"Error sending message: {e}")
    
    #def send_command(self, command):
        #"""Send a command message"""
        #self.send_variable_message(MessageType.COMMAND, command)
    
    def command_loop(self):
        # Send command packets 20hz, command 1hz
        count=0       
        while self.running:
            cmd = CommandMessage(self.command)
            self.send_fixed_message(cmd)
            
            # publish heartbeat every second
            if count % 20 == 0:
                hb = HeartbeatMessage(counter=0)
                self.send_fixed_message(hb)
            count += 1
            time.sleep(0.05)
    
    def listen_loop(self):
        """Listen for all messages from drone"""
        self.listen_socket.settimeout(0.1)
        
        while self.running:
            try:
                data, addr = self.listen_socket.recvfrom(65536)
                self.stats['total_received'] += 1
                # Parse message using MessageParser
                try:
                    message = MessageParser.parse(data)
                    #print("2 messsage.type:", message.msg_type)
                    self.handle_message(message)
                except ValueError as e:
                    self.stats['parse_errors'] += 1
                    print(f"Parse error: {e}")
                    continue
                    
            except socket.timeout:
                continue
            except Exception as e:
                if self.running:
                    print(f"Error receiving message: {e}")
    
    def handle_message(self, message):
        """Handle received messages based on type"""
        msg_type = message.msg_type
        
        # Track counter for this message type
        if msg_type not in self.recv_counter:
            self.recv_counter[msg_type] = message.counter
        
        if msg_type == MessageType.HEARTBEAT:
            print(f"[HEARTBEAT] #{message.counter}:")          
        elif msg_type == MessageType.STATUS:
            print(f"[STATUS] #{message.counter}:")
            
        elif msg_type == MessageType.VIDEO_FRAME:
            self.handle_video_frame(message)
            #print(f"[VIDEO] #{message.counter}: {len(message.data)} bytes")
         
        else:
            print(f"[UNKNOWN] Type {msg_type}, #{message.counter}")
    
    def handle_video_frame(self, message):
        """Handle video frame message"""
        # 6363 03 f901 a705 03 15 00 00 00 78 05 00 00 00 00 00 0000000000000000000005d00200002200000000000002000000000000010002007805 ffd8ffe00
        # 
        START=47
        #print(f"JPEG Data: {message.data[START:START+4]} ")
        #print(f"JPEG End: {message.data[-2:]} ")
        # trim header and append to buffer
        self.img_buff +=message.data[START:]

        # If not end of JPEG, wait for more data
        if self.img_buff[-2:] != b'\xff\xd9':
            #print(f"Incomplete JPEG frame...{self.img_buff[-2:]}")
            return
        # Complete JPEG received
        #print("Complete JPEG")  
        try:
            # Decode JPEG data
            nparr = np.frombuffer(self.img_buff, np.uint8)
    
            # Try to decode as image
            import cv2
            frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            
            if frame is not None:
                # Convert BGR to RGB for pygame
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                
                # Update frame buffer
                with self.frame_lock:
                    self.current_frame = frame
                    self.frame_count += 1
                    
                    # Calculate FPS
                    current_time = time.time()
                    elapsed = current_time - self.last_frame_time
                    if elapsed >= 1.0:
                        self.fps = self.frame_count / elapsed
                        self.frame_count = 0
                        self.last_frame_time = current_time
            
        except Exception as e:
            print(f"Error decoding video frame: {e}")
        self.img_buff = b''
    
    def render_loop(self):
        """Main pygame rendering loop"""
        while self.running:
            # Handle pygame events
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self.running = False
                elif event.type == pygame.KEYDOWN:
                    self.handle_pygame_key(event.key, True)
                elif event.type == pygame.KEYUP:
                    self.handle_pygame_key(event.key, False)
            
            # Clear screen
            self.screen.fill((20, 20, 40))
            
            # Render video frame (left side)
            video_width = 800
            with self.frame_lock:
                if self.current_frame is not None:
                    try:
                        # Resize frame to fit video area
                        frame_height, frame_width = self.current_frame.shape[:2]
                        aspect_ratio = frame_width / frame_height
                        
                        if aspect_ratio > video_width / self.screen_height:
                            new_width = video_width
                            new_height = int(video_width / aspect_ratio)
                        else:
                            new_height = self.screen_height
                            new_width = int(self.screen_height * aspect_ratio)
                        
                        import cv2
                        resized = cv2.resize(self.current_frame, (new_width, new_height))
                        
                        # Convert to pygame surface
                        frame_surface = pygame.surfarray.make_surface(
                            np.transpose(resized, (1, 0, 2))
                        )
                        
                        # Display on left side
                        y = (self.screen_height - new_height) // 2
                        self.screen.blit(frame_surface, (0, y))
                        
                    except Exception as e:
                        print(f"Error rendering frame: {e}")
            
            # Draw telemetry panel (right side)
            self.draw_telemetry_panel(video_width)
            
            # Draw overlay text
            self.draw_overlay()
            
            pygame.display.flip()
            self.clock.tick(60)  # 60 FPS rendering
    
    def draw_telemetry_panel(self, x_offset):
        """Draw telemetry information panel"""
        panel_x = x_offset + 20
        y = 20
        line_height = 25
        
        # Panel background
        panel_width = self.screen_width - x_offset - 40
        panel_height = self.screen_height - 40
        pygame.draw.rect(self.screen, (40, 40, 60), 
                        (x_offset + 10, 10, panel_width, panel_height), 0, 5)
        
        # Title
        title = self.font.render('TELEMETRY', True, (255, 255, 100))
        self.screen.blit(title, (panel_x, y))
        y += line_height + 10
        
        with self.telemetry_lock:
            # Position
            pos_title = self.font.render('Position:', True, (100, 200, 255))
            self.screen.blit(pos_title, (panel_x, y))
            y += line_height
            
            pos_x = self.small_font.render(f"  X: {self.position['x']:8.2f} m", True, (200, 200, 200))
            self.screen.blit(pos_x, (panel_x, y))
            y += line_height - 5
            
            pos_y = self.small_font.render(f"  Y: {self.position['y']:8.2f} m", True, (200, 200, 200))
            self.screen.blit(pos_y, (panel_x, y))
            y += line_height - 5
            
            pos_z = self.small_font.render(f"  Z: {self.position['z']:8.2f} m", True, (200, 200, 200))
            self.screen.blit(pos_z, (panel_x, y))
            y += line_height + 10
            
            # Attitude
            att_title = self.font.render('Attitude:', True, (100, 200, 255))
            self.screen.blit(att_title, (panel_x, y))
            y += line_height
            
            att_roll = self.small_font.render(f"  Roll:  {self.attitude['roll']:7.1f}°", True, (200, 200, 200))
            self.screen.blit(att_roll, (panel_x, y))
            y += line_height - 5
            
            att_pitch = self.small_font.render(f"  Pitch: {self.attitude['pitch']:7.1f}°", True, (200, 200, 200))
            self.screen.blit(att_pitch, (panel_x, y))
            y += line_height - 5
            
            att_yaw = self.small_font.render(f"  Yaw:   {self.attitude['yaw']:7.1f}°", True, (200, 200, 200))
            self.screen.blit(att_yaw, (panel_x, y))
            y += line_height + 10
            
            # Battery
            batt_title = self.font.render('Battery:', True, (100, 200, 255))
            self.screen.blit(batt_title, (panel_x, y))
            y += line_height
            
            # Battery percentage with color
            pct = self.battery['percentage']
            if pct > 50:
                color = (0, 255, 0)
            elif pct > 20:
                color = (255, 255, 0)
            else:
                color = (255, 0, 0)
            
            batt_pct = self.small_font.render(f"  Level: {pct:3d}%", True, color)
            self.screen.blit(batt_pct, (panel_x, y))
            y += line_height - 5
            
            batt_volt = self.small_font.render(f"  Voltage: {self.battery['voltage']:.2f} V", True, (200, 200, 200))
            self.screen.blit(batt_volt, (panel_x, y))
            y += line_height - 5
            
            batt_curr = self.small_font.render(f"  Current: {self.battery['current']:.2f} A", True, (200, 200, 200))
            self.screen.blit(batt_curr, (panel_x, y))
            y += line_height + 10
        
        # Statistics
        stats_title = self.font.render('Statistics:', True, (100, 200, 255))
        self.screen.blit(stats_title, (panel_x, y))
        y += line_height
        
        sent = self.small_font.render(f"  Sent: {self.stats['total_sent']}", True, (200, 200, 200))
        self.screen.blit(sent, (panel_x, y))
        y += line_height - 5
        
        recv = self.small_font.render(f"  Received: {self.stats['total_received']}", True, (200, 200, 200))
        self.screen.blit(recv, (panel_x, y))
        y += line_height - 5
        
        errors = self.small_font.render(f"  Parse Errors: {self.stats['parse_errors']}", True, (255, 100, 100))
        self.screen.blit(errors, (panel_x, y))
    
    def draw_overlay(self):
        """Draw status overlay on video"""
        # FPS counter
        fps_text = self.font.render(f'FPS: {self.fps:.1f}', True, (0, 255, 0))
        self.screen.blit(fps_text, (10, 10))
        
        # Message counter
        counter_text = self.font.render(f'Msg: {self.send_counter}', True, (255, 255, 0))
        self.screen.blit(counter_text, (10, 35))
        
        # Controls hint
        hint_text = self.small_font.render('ESC: Exit | T: Takeoff | L: Land | WASD: Move | Arrow Keys: Move', True, (200, 200, 200))
        self.screen.blit(hint_text, (10, self.screen_height - 25))
    
    def handle_pygame_key(self, key, pressed):
        """Handle pygame key events"""
        if not pressed:
            self.command = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0, 'mode': 0}
            return

        # Map pygame keys to commands
        key_map = {
            pygame.K_t: 'takeoff',
            pygame.K_l: 'land',
            pygame.K_w: 'forward',
            pygame.K_s: 'back',
            pygame.K_a: 'left',
            pygame.K_d: 'right',
            pygame.K_e: 'emergency',
            pygame.K_UP: 'up',
            pygame.K_DOWN: 'down',
            pygame.K_LEFT: 'ccw',
            pygame.K_RIGHT: 'cw',
            pygame.K_ESCAPE: None,  # Handled separately
        }
        
        if key == pygame.K_ESCAPE:
            print("ESC pressed - shutting down...")
            self.running = False

        elif key in key_map:
            command = key_map[key]
            if command=='emergency':
                self.command['mode']=2
            elif command=='land':
                self.command['mode']=1
            elif command=='takeoff':
                self.command['mode']=1
            else:
                self.command['mode']=0

            if command in ['forward', 'back', 'left', 'right', 'up', 'down', 'ccw', 'cw']:
                scale = 0.5
                if command=='forward':
                    self.command['x']=scale
                elif command=='back':
                    self.command['x']=-scale
                elif command=='left':
                    self.command['y']=-scale
                elif command=='right':
                    self.command['y']=scale
                elif command=='up':
                    self.command['z']=scale
                elif command=='down':
                    self.command['z']=-scale
                elif command=='ccw':
                    self.command['yaw']=-scale
                elif command=='cw':
                    self.command['yaw']=scale
            
    
    def start(self):
        """Start all threads"""
        print("\n=== Drone Control Started ===")
        print("\nKeyboard Controls:")
        print("  T - Takeoff | L - Land | E - Emergency")
        print("  W/S/A/D - Movement")
        print("  Arrow Keys - Up/Down | J/H - Rotate")
        print("  ESC - Exit")
        print("\n=============================\n")
        
        # Start threads
        self.command_thread = threading.Thread(target=self.command_loop, daemon=True)
        self.listen_thread = threading.Thread(target=self.listen_loop, daemon=True)
        
        self.command_thread.start()
        self.listen_thread.start()
        
        # Run pygame loop in main thread
        try:
            self.render_loop()
        except KeyboardInterrupt:
            print("\nKeyboard interrupt received...")
        finally:
            self.stop()
    
    def stop(self):
        """Stop all threads and close sockets"""
        print("\nStopping drone controller...")
        self.running = False
        
        # Wait for threads
        if self.command_thread:
            self.command_thread.join(timeout=2)
        if self.listen_thread:
            self.listen_thread.join(timeout=2)
        
        # Close sockets
        #self.command_socket.close()
        self.listen_socket.close()
        
        # Cleanup pygame
        pygame.quit()
        
        print("Drone controller stopped")


def main():
    # Configuration - adjust these to match your drone
    COMMAND_HOST = '192.168.0.1'  # Drone IP address
    COMMAND_PORT = 40000             # Drone command port
    LISTEN_HOST = '0.0.0.0'         # Local IP to bind
    LISTEN_PORT = 56347             # Port for receiving all messages
    
    # Create and start controller
    controller = DroneController(
        command_host=COMMAND_HOST,
        command_port=COMMAND_PORT,
        listen_host=LISTEN_HOST,
        listen_port=LISTEN_PORT
    )
    
    controller.start()


if __name__ == "__main__":
    main()