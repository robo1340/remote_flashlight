from time import sleep
from time import ticks_ms
from machine import UART
from machine import Pin
import select
from random import random
import struct
import config
from ws2812 import WS2812

PAYLOAD_TYPE_LIGHT_COMMAND_ON = 0x01
PAYLOAD_TYPE_LIGHT_COMMAND_OFF = 0x02

PAYLOAD_TYPE_ACK_LIGHT_COMMAND_ON = 0x11
PAYLOAD_TYPE_ACK_LIGHT_COMMAND_OFF = 0x12

PAYLOAD_TYPE_BEACON = 0x80

BLACK = (0, 0, 0)
RED = (255, 0, 0)
ORANGE = (204, 85, 0)
YELLOW = (255, 150, 0)
GREEN = (0, 255, 0)
CYAN = (0, 255, 255)
BLUE = (0, 0, 255)
PURPLE = (180, 0, 255)
WHITE = (255, 255, 255)
#COLORS = (BLACK, RED, YELLOW, GREEN, CYAN, BLUE, PURPLE, WHITE)

MODE_NORMAL, MODE_WAKEUP, MODE_POWERSAVE, MODE_SLEEP = range(4)

FREQUENCIES = {
    0x32: '433',
    0x38: '470',
    0x44: '915',
    0x45: '868',
    0x46: '170',
    0x50: 'unkown'
}

DEFAULT_PARAMETERS = bytearray(b'\xc0\x00\x00\x1a\x17\x44')

PERMANENT = 0xc0
TEMPORARY = 0xc2

CMD_READ_PARAMETERS = b'\xc1\xc1\xc1'
CMD_READ_VERSION = b'\xc3\xc3\xc3'
CMD_RESET = b'\xc4\xc4\xc4'

BYTE_HEAD, BYTE_ADDH, BYTE_ADDL, BYTE_SPED, BYTE_CHAN, BYTE_OPTION = range(6)

BIT_LAYOUT = {
    'addh': {
        'byte': BYTE_ADDH,
        'default': 0x00,
        'max': 0xFF,
    },
    'addl': {
        'byte': BYTE_ADDL,
        'default': 0x00,
        'max': 0xFF,
    },
    'uart_parity': {
        'byte': BYTE_SPED,
        'pos': 6,
        'bits': 2,
        'default': 0b00,
        'max': 0b11,
        'doc': ['8N1', '8O1', '8E1', '8N1'],
    },
    'uart_baud': {
        'byte': BYTE_SPED,
        'pos': 3,
        'bits': 3,
        'default': 0b011,
        'max': 0b111,
        'doc': ['1200', '2400', '4800', '9600', '19200', '38400', '57600', '115200'],
    },
    'air_data_rate': {
        'byte': BYTE_SPED,
        'pos': 0,
        'bits': 3,
        'default': 0b010,
        'max': 0b111,
        'doc': ['0.3k', '1.2k', '2.4k', '4.8k', '9.6k', '19.2k', '19.2k', '19.2k'],
    },
    'chan': {
        'byte': BYTE_CHAN,
        'default': 0x06,
        'max': 0x1f,
    },
    'transmission_mode': {
        'byte': BYTE_OPTION,
        'pos': 7,
        'bits': 1,
        'default': 0b0,
        'max': 0b1,
        'doc': ['transparent', 'fixed'],
    },
    'io_drive_mode': {
        'byte': BYTE_OPTION,
        'pos': 6,
        'bits': 1,
        'default': 0b1,
        'max': 0b1,
        'doc': ['TXD and AUX push-pull, RXD pull-up', 'TXD, RXD and AUX open-collector'],
    },
    'wake_up_time': {
        'byte': BYTE_OPTION,
        'pos': 3,
        'bits': 3,
        'default': 0b000,
        'max': 0b010,
        'doc': ['250ms', '500ms', '750ms', '1000ms', '1250ms', '1500ms', '1750ms', '2000ms'],
    },
    'fec_switch': {
        'byte': BYTE_OPTION,
        'pos': 2,
        'bits': 1,
        'default': 0b1,
        'max': 0b1,
        'doc': ['off', 'on'],
    },
    'transmission_power': {
        'byte': BYTE_OPTION,
        'pos': 0,
        'bits': 2,
        'default': 0b00,
        'max': 0b11,
        'doc': ['30dBm', '27dBm', '24dBm', '21dBm'],
    },
}

class InputSwitches:
    def __init__(self):
        self.s1 = Pin(26, Pin.IN, Pin.PULL_UP)
        self.s2 = Pin(27, Pin.IN, Pin.PULL_UP)
        self.s3 = Pin(28, Pin.IN, Pin.PULL_UP)
        self.s4 = Pin(29, Pin.IN, Pin.PULL_UP)
        self.s5 = Pin( 6, Pin.IN, Pin.PULL_UP)
        
    def check(self):
        #return (self.s1.value(), self.s2.value(), self.s3.value(), self.s4.value(), self.s5.value())
        return (self.s5.value(), self.s4.value(), self.s3.value(), self.s2.value(), self.s1.value())

class Ebyte:
    # def init_pins(self):
    #     raise NotImplementedError

    def pin_wait_delay(self):
        raise NotImplementedError

    def set_mode(self, mode):
        raise NotImplementedError

    def wait_for_aux_pin(self):
        raise NotImplementedError

    def __init__(self):
        self._serial = UART(0, baudrate=9600, tx=Pin(0), rx=Pin(1))                         # init with given baudrate
        self._serial.init(9600, bits=8, parity=None, stop=1) # init with given parameters
        
        self._pin_m0 =  Pin(4, Pin.OUT)#Pin(8, Pin.OUT)
        self._pin_m1 =  Pin(2, Pin.OUT)#Pin(9, Pin.OUT)
        self._pin_aux = Pin(7, Pin.IN)#, Pin.PULL_UP)
        
        #self._pin_m0 =  Pin(8, Pin.OUT)
        #self._pin_m1 =  Pin(9, Pin.OUT)
        #self._pin_aux = Pin(5, Pin.IN)#, Pin.PULL_UP)

        self._parameters = DEFAULT_PARAMETERS

        self._version_data = self.read_version_number()

        self.set_mode(MODE_NORMAL)

    def get_bit(self, byte, position, length):
        return byte >> position & ((1 << length) - 1)

    def set_bit(self, byte, position, length, value):
        mask = (1 << length) - 1
        return (byte & ~(mask << position) | ((value & mask) << position))

    def __getattr__(self, name):
        if name == 'address':
            return self.addh << 8 | self.addl
        else:
            try:
                layout = BIT_LAYOUT[name]

                # bitmask
                if 'bits' in layout:
                    return self.get_bit(
                        self._parameters[layout['byte']],
                        layout['pos'],
                        layout['bits'],
                    )
                else:
                    return self._parameters[layout['byte']]

            except KeyError as err:
                raise UserWarning(f'not a valid property: {err}')

    def __setattr__(self, name, value):
        if name.startswith('_'):
            object.__setattr__(self, name, value)
            return

        if name == 'address':
            self.addh = (value & 0xffff) >> 8
            self.addl = value & 0xff
        else:
            try:
                layout = BIT_LAYOUT[name]

                if value > layout['max']:
                    raise UserWarning(f'value ({value}) for {name} must be <= {layout["max"]}')

                # bitmask
                if 'bits' in layout:
                    self._parameters[layout['byte']] = self.set_bit(
                        self._parameters[layout['byte']],
                        layout['pos'],
                        layout['bits'],
                        value
                    )

                # whole byte
                else:
                    self._parameters[layout['byte']] = value

            except KeyError as err:
                raise UserWarning(f'not a valid property: {err}')

    def flush(self):
        #self._serial.reset_input_buffer()
        self._serial.flush()

    def read_version_number(self):
        self.set_mode(MODE_SLEEP)

        self._serial.write(CMD_READ_VERSION)

        self.pin_wait_delay()
        while self._serial.any():

            #print(self._serial.read(2))
            head, freq, version, features = self._serial.read(4)

            return {
                'freq': freq,
                'version': version,
                'features': features,
            }

        self.set_mode(MODE_NORMAL)

    def show_parameters(self):
        def format_value(name):
            value = getattr(self, name)
            return f'{BIT_LAYOUT[name]["doc"][value]} ({value})'

        frequency = FREQUENCIES[self._version_data['freq']]

        to_return = ''
        to_return += "Version:\n"
        to_return += "--------\n"
        to_return += "Frequency: %sMHz\n" % (frequency,) 
        to_return += "Version: %s\n" % (self._version_data['version'],)
        to_return += "Features: %s\n" % (self._version_data['features'],)
        to_return += "Address/channel:\n"
        to_return += "----------------\n"
        to_return += "addh: 0x%02X\n" %(self.addh,)
        to_return += "addl: 0x%02X\n" %(self.addl,)
        to_return += "address: 0x%04X\n" % (self.address,)
        to_return += "chan: 0x%02X\n" % (self.chan,)
        to_return += "speed:\n"
        to_return += "-----\n"
        to_return += "parity_bit: %s\n" % (format_value('uart_parity'),)
        to_return += "uart_baud: %s\n" % (format_value('uart_baud'),)
        to_return += "air_data_rate: %s\n" % (format_value('air_data_rate'),)
        to_return += "option:\n"
        to_return += "-------\n"
        to_return += "transmission_mode: %s\n" % (format_value('transmission_mode'),)
        to_return += "io_drive_mode: %s\n" % (format_value('io_drive_mode'),)
        to_return += "wake_up_time: %s\n" % (format_value('wake_up_time'),)
        to_return += "fec_switch: %s\n" %(format_value('fec_switch'),)
        to_return += "transmission_power: %s\n" %(format_value('transmission_power'),)
        return to_return

    def read_parameters(self):
        self.set_mode(MODE_SLEEP)

        self._serial.write(CMD_READ_PARAMETERS)

        self.pin_wait_delay()

        while self._serial.any():

            self._parameters = bytearray(self._serial.read(6))

            return self.show_parameters()

        self.set_mode(MODE_NORMAL)

    def write_parameters(self, permanent=False):
        """Write the parameters to the module.
        This function temporary sets the serial port to 9600, 8N1 before writing
        and then restores the former settings after it's done.
        """

        # save the current serial port settings
        old_baudrate = self._serial.baudrate
        old_parity = self._serial.parity
        old_stopbits = self._serial.stopbits

        # the ebyte modules can only save the settings in this mode
        self._serial.baudrate = 9600
        self._serial.parity = serial.PARITY_NONE
        self._serial.stopbits = serial.STOPBITS_ONE

        sleep(0.1)  # necessary?

        self.set_mode(MODE_SLEEP)

        self.flush()

        self._parameters[0] = PERMANENT if permanent else TEMPORARY
        self._serial.write(self._parameters)

        self.wait_for_aux_pin()

        # restore serial settings
        self._serial.baudrate = old_baudrate
        self._serial.parity = old_parity
        self._serial.stopbits = old_stopbits

        self.set_mode(MODE_NORMAL)
    
    def pin_wait_delay(self):
        sleep(0.04)

    def set_mode(self, mode):
        if mode == MODE_NORMAL:
            self._pin_m0.value(0)
            self._pin_m1.value(0)

        if mode == MODE_WAKEUP:
            self._pin_m0.value(1)
            self._pin_m1.value(0)

        if mode == MODE_POWERSAVE:
            self._pin_m0.value(0)
            self._pin_m1.value(1)

        if mode == MODE_SLEEP:
            self._pin_m0.value(1)
            self._pin_m1.value(1)

        self.pin_wait_delay()

    def wait_for_aux_pin(self):
        if self._pin_aux:
            while not self._pin_aux.value():
                pass
        else:
            self.pin_wait_delay()
            
def init_radio(addr=None):
    e = Ebyte()
    if (addr is not None):
        setattr(e, 'address', addr)
    setattr(e, 'transmission_mode', 1)
    setattr(e, 'transmission_power', 0)
    setattr(e, 'air_data_rate', 1)
    
    print(e.show_parameters())
    return e

class Retry:
    def __init__(self):
        self.last = ticks_ms()
        #self.remaining = 3
        self.retry_ms = 4000
        self.retry_inc = 1.2
        self.retry_max = 4500
    def check(self):
        if (ticks_ms() - self.last) > self.retry_ms: #time to retry
            self.retry_ms = int(self.retry_ms * self.retry_inc)
            if (self.retry_ms > self.retry_max):
                self.retry_ms = self.retry_max
            self.retry_ms += 250*random()
            self.last = ticks_ms()
            return True
        return False

class State:
    def __init__(self, ebyte):
        self.ebyte = ebyte
        self.ebyte.set_mode(MODE_NORMAL)
        self.to_send = []
        self.pending_on_commands = {}
        self.pending_off_commands = {}
        self.lights_present = {}
        self.current_light_states = {0:-1,1:-1,2:-1,3:-1,4:-1}
        self.desired_light_states = {0:0,1:0,2:0,3:0,4:0}
        self.light_ack_colors = {0:RED,1:YELLOW,2:GREEN,3:BLUE,4:PURPLE}
        
        self.led_power = Pin(11,Pin.OUT)
        self.led_power.value(1)
        self.led = WS2812(12,1, brightness=0.05)#WS2812(pin_num,led_count)
        self.led_off = True
        self.led_off_time = -1
        self.led_set_off()
        self.led_next_color = []
    
    def led_set_off(self):
        self.led_off = True
        self.led.pixels_fill(BLACK)
        self.led.pixels_show()
    
    def led_set_color(self, color, time_ms):
        self.led_next_color.append((color, time_ms))
        self.led_off = False
            
    def send(self, addr, ch, typ, length=0):
        print('send(0x%X) %d' % (addr,ticks_ms()))
        b = struct.pack('>HBBH', addr, ch, typ, length)
        self.to_send.append(b)
    
    def get_next_to_send(self):
        if (len(self.to_send)==0):
            return None
        return self.to_send.pop(0)
    
    def process_received_bytes(self, rcv_bytes):
        if (len(rcv_bytes) < 6):
            return
        dst, ch, typ, length = struct.unpack('>HBBH', rcv_bytes[0:6])
        #print('rx 0x%02X 0x%X %d %d' % (dst, ch, typ, length))
        if (typ == PAYLOAD_TYPE_ACK_LIGHT_COMMAND_ON):
            src, = struct.unpack('>H', rcv_bytes[6:8])
            print('PAYLOAD_TYPE_ACK_LIGHT_COMMAND_ON from %X' % (src,))
            ind = src-0x1337
            self.current_light_states[ind] = 0
            self.led_set_color(self.light_ack_colors[ind], 500)
            if (ind in self.pending_on_commands):
                self.pending_on_commands.pop(ind)
        elif (typ == PAYLOAD_TYPE_ACK_LIGHT_COMMAND_OFF):
            src, = struct.unpack('>H', rcv_bytes[6:8])
            print('PAYLOAD_TYPE_ACK_LIGHT_COMMAND_OFF from %X' % (src,))
            ind = src-0x1337
            self.current_light_states[ind] = 1
            self.led_set_color(self.light_ack_colors[ind], 500)
            if (ind in self.pending_off_commands):
                self.pending_off_commands.pop(ind)
        elif (typ == PAYLOAD_TYPE_BEACON):
            #print(rcv_bytes)
            src,state = struct.unpack('>HB', rcv_bytes[6:9])
            #print('PAYLOAD_TYPE_BEACON from %X' % (src,))
            ind = src-0x1337
            if (ind < 0):
                return
            if (ind not in self.lights_present):
                self.led_set_color(self.light_ack_colors[ind], 1000)
                print('new peer %d' % (ind,))
                self.lights_present[ind] = True
                print(self.lights_present)
            self.current_light_states[ind] = state

    def check_for_retransmits(self):
        now = ticks_ms()
        for ind, retry in self.pending_on_commands.items():
            rc = retry.check()
            if (rc == True):
                self.send(0x1337+ind, 0x04, PAYLOAD_TYPE_LIGHT_COMMAND_ON)
        for ind, retry in self.pending_off_commands.items():
            rc = retry.check()
            if (rc == True):
                self.send(0x1337+ind, 0x04, PAYLOAD_TYPE_LIGHT_COMMAND_OFF)

        
        for ind, desired in self.desired_light_states.items():
            if (desired != self.current_light_states[ind]):
                #print(self.lights_present)
                #print(ind)
                #print(self.lights_present)
                if (desired == 0): #turn light on
                    
                    if (ind not in self.pending_on_commands) and (ind not in self.pending_off_commands) and (ind in self.lights_present): #not already sent
                        self.send(0x1337+ind, 0x04, PAYLOAD_TYPE_LIGHT_COMMAND_ON)
                        self.pending_on_commands[ind] = Retry()
                elif (desired == 1): #turn light off
                    if (ind not in self.pending_off_commands) and (ind not in self.pending_on_commands) and (ind in self.lights_present): #not already sent
                        self.send(0x1337+ind, 0x04, PAYLOAD_TYPE_LIGHT_COMMAND_OFF)
                        self.pending_off_commands[ind] = Retry()
            else: #desired == current
                if (ind in self.pending_on_commands):
                    self.pending_on_commands.pop(ind)
                if (ind in self.pending_off_commands):
                    self.pending_off_commands.pop(ind)
       
    def run_led(self):
        if (self.led_off == False) and (ticks_ms() > self.led_off_time):
            if (len(self.led_next_color) != 0):
                next_color, time_ms = self.led_next_color.pop(0)
                #print('next color %s' % (next_color,))
                self.led.pixels_fill(next_color)
                self.led.pixels_show()
                self.led_off_time = ticks_ms() + time_ms
            else:
                #print('led_set_off()')
                self.led_set_off()
 
def main(): 
    
    print("Initializing hardware...")
    e = init_radio(addr=config.MY_ADDR)
    sleep(1)
    print('starting...')
    seq = 0
    on = False
    state = State(e)
    switches = InputSwitches()
    state.led_set_color(BLUE,500)
    
    poller = select.poll()
    poller.register(state.ebyte._serial, select.POLLIN)
    
    next_tx = ticks_ms() + 250*random() + 250
    
    #while True:
    #    sleep(2)
    #    print('on')
    #    light.on()
    #    sleep(2)
    #    print('off')
    #    light.off()
    
    while True: 
        events = poller.poll(50)
        if events:
            for file_obj, event in events:
                if (event & select.POLLIN):
                    while (state.ebyte._pin_aux.value()==0):
                        pass
                    rc = state.ebyte._serial.any()
                    if (rc > 0):
                        rcv_bytes = state.ebyte._serial.read(rc)
                        state.process_received_bytes(rcv_bytes)
        to_send = state.get_next_to_send()
        if (to_send is not None):
            state.ebyte._serial.write(to_send)
        #continue
        #print(switches.check())
        for ind, value in enumerate(switches.check()):
            state.desired_light_states[ind] = value              
        state.check_for_retransmits()
        state.run_led()

if __name__ == "__main__":
    main()








