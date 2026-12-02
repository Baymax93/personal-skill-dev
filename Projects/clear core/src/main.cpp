#include <Arduino.h>
#include "ClearCore.h"

// Declares a variable used to write new states to the output. We will toggle
// this true/false.
bool outputState;

int main() {
    // Configure pins IO-0 through IO-5 as digital outputs. These are the only
    // pins that support digital output mode.
    ConnectorIO0.Mode(Connector::OUTPUT_DIGITAL);
    ConnectorIO1.Mode(Connector::OUTPUT_DIGITAL);
    ConnectorIO2.Mode(Connector::OUTPUT_DIGITAL);
    ConnectorIO3.Mode(Connector::OUTPUT_DIGITAL);
    ConnectorIO4.Mode(Connector::OUTPUT_DIGITAL);
    ConnectorIO5.Mode(Connector::OUTPUT_DIGITAL);

    // The connectors are all set up; start the loop with turning them all on.
    outputState = true;

    while (true) {
        // Toggle the digital output state.
        if (outputState) {
            ConnectorIO0.State(true);
            ConnectorIO1.State(true);
            ConnectorIO2.State(true);
            ConnectorIO3.State(true);
            ConnectorIO4.State(true);
            ConnectorIO5.State(true);
        }
        else {
            ConnectorIO0.State(false);
            ConnectorIO1.State(false);
            ConnectorIO2.State(false);
            ConnectorIO3.State(false);
            ConnectorIO4.State(false);
            ConnectorIO5.State(false);
        }
            ConnectorIO0.State(true);
            Delay_ms(500);
            ConnectorIO0.State(false);
            Delay_ms(500);
            ConnectorIO1.State(true);
            Delay_ms(500);
            ConnectorIO1.State(false);
            Delay_ms(500);
            ConnectorIO2.State(true);
            Delay_ms(500);
            ConnectorIO2.State(false);
            Delay_ms(500);
            ConnectorIO3.State(true);
            Delay_ms(500);
            ConnectorIO3.State(false);
            Delay_ms(500);
            ConnectorIO4.State(true);
            Delay_ms(500);
            ConnectorIO4.State(false);
            Delay_ms(500);
            ConnectorIO5.State(true);
            Delay_ms(500);
            ConnectorIO5.State(false);
            Delay_ms(500);


        // Toggle the state to write in the next loop.
        outputState = !outputState;

        // Wait a second, then repeat.
        Delay_ms(3000);
    }
}