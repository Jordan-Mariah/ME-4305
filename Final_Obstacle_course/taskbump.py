"""Skeletal bump reader; pins and electrical configuration come from main.py."""

"""Read six active-low bump switches with interrupt debounce."""

from array import array
from pyb import Pin, ExtInt, disable_irq, enable_irq

# Connect GND-R and GND-L to Nucleo ground. Inputs need pull-ups.


class TaskBump:
    def __init__(self, bump_status, estop_latch, garage_bump_mode, wall_contact_event, debounce_ms=30):
        self.garage_bump_mode = garage_bump_mode
        self.wall_contact_event = wall_contact_event
        self.estop_latch = estop_latch
        self.bump_status = bump_status  # main: Share(False, bool)
        self.debounce_ms = debounce_ms
        # One bit per EXTI line; [current cycle, previous cycle].
        self._db_mask = array("H", [0, 0])
        self._callbacks = {}
        self._pins = {}
        # Indexed in terms of the external interrupt line- interupter not allocate mem.
        self._pressed = array("B", [0] * 16)

        # pight pin
        pin_right = Pin("PC8", Pin.IN, Pin.PULL_UP)# pin CP8, as digital input, w/ a pullup res. 
        line_right = pin_right.pin() #gets value 8
        self._pins[line_right] = pin_right #store pin objectin dict. key for later callback
        #if voltage level is 0 (button pressed) then store a 1 in the dictionary key 
        self._pressed[line_right] = 1 if pin_right.value() == 0 else 0

        # left pin
        pin_left = Pin("PC9", Pin.IN, Pin.PULL_UP)# pin PC9, as digital input, w/ a pullup res. 
        line_left = pin_left.pin() #gets value 9
        self._pins[line_left] = pin_left #store in dict. key for later callback
        self._pressed[line_left] = 1 if pin_left.value() == 0 else 0

        # Finish storing all interrupt objects before allowing callbacks.
        irq_state = disable_irq() #dissables interupt requests and returns previous interupt state (true/ false)
        try:
            #Create interupt objects for both pins 
            for line in self._pins:
                self._callbacks[line] = ExtInt(
                    self._pins[line], # the pin object of interest
                    ExtInt.IRQ_RISING_FALLING, #notice high-low and low-high endges
                    Pin.PULL_UP, #enable pullup (internal)
                    self._callback #func that calls when endge occurs
                )
                #store pressed if grounded
                self._pressed[line] = 1 if self._pins[line].value() == 0 else 0
        finally:
            enable_irq(irq_state)#restore interupt state that was true before checking pins

        self._publish_status()

    def _callback(self, isr_src):
        """runs when a pin changes state"""
        self._db_mask[0] |= 1 << isr_src #set the bits 8 and 9 or bd mask
        self._callbacks[isr_src].disable()#dissable the interupt created in setup
        #re swich and check if pressed
        self._pressed[isr_src] = 1 if self._pins[isr_src].value() == 0 else 0 #[0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]

        if self._pressed[isr_src]:
            if self.garage_bump_mode.value:
                self.wall_contact_event.value = True
            else:
                self.estop_latch.value = True

    def contacts_released(self):
        return all(pin.value() != 0 for pin in self._pins.values())

    def reset_if_released(self):
        irq_state = disable_irq()
        try:
            # ** Refresh cached contact states before attempting reset.
            for line, pin in self._pins.items():
                self._pressed[line] = 1 if pin.value() == 0 else 0

            if any(self._pressed[line] for line in self._pins):
                self.estop_latch.value = True
                return False

            self.bump_status.value = False
            self.estop_latch.value = False
            return True
        finally:
            enable_irq(irq_state)

    def _publish_status(self):
        bumped = False #initial status of bump
        for line in self._pins:
            if self._pressed[line] == 1:
                bumped = True #update bump status if either bump sensor pressed
        self.bump_status.value = bumped
        if bumped:
            if self.garage_bump_mode.value:
                self.wall_contact_event.value = True
            else:
                self.estop_latch.value = True

    def disable(self):
        """dissabel bump interupt objects"""
        for line in self._callbacks: #loop over 8 and 9
            self._callbacks[line].disable() #get interupt objects for 8 and 9 and dissable them

    def run(self):
        """Schedule at debounce_ms or longer; yield without blocking."""
        while True:
            #dissable interupts and save pre. state so callback doesnt set mask partwayt hrough reading
            irq_state = disable_irq()
            try:
                reenable_mask = self._db_mask[1]#store previous mask
                self._db_mask[1] = self._db_mask[0] #previous mask = current mask
                self._db_mask[0] = 0 #current mask = 0 (next cycle)
            finally:
                enable_irq(irq_state)#back to O.G. interupt state

           #go through dict. value and key: line- external interupt (8 or 9) and  interupt object -right_interrupt or left_interrupt
            for line, interrupt in self._callbacks.items():
                if reenable_mask & (1 << line): #is the lines bit set in the reenable mask
                    interrupt.enable()#turn switches interupt on so then futiure edges can cal callback
                    irq_state = disable_irq()#blcok interupts so we can read
                    try:
                        #Check if pin pressed
                        self._pressed[line] = 1 if self._pins[line].value() == 0 else 0
                    finally:
                        enable_irq(irq_state)#restore prev. interrupt state

            # True while any contact is pressed; this is not an event latch.
            self._publish_status()
            yield 0

