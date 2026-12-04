// pump.h - what pump.c offers to other files
int  pump_on(void);          // call once at the start: pump starts running (0 = OK)
void pick_object(void);      // suck: chocolate sticks to the cup
void drop_object(void);      // let go: chocolate falls
void pump_off(void);         // call once at the end: pump stops
