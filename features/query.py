# ==================== Feature: queries ====================
# Three queries: the current speed setting with speed?, the remaining battery with battery?, the SDK (software development kit) version with sdk?
# Results are printed in the terminal, and also shown at the top left of the window when video is loaded
from djitellopy.tello import TelloException

QUERY_TIMEOUT = 3   # seconds to wait for a query reply

query_text = ''     # result of the latest query, in English, shown in the window

# Send a query command and wait for a numeric reply; raises an error if there is no reply or it returns error
def query_ask(cmd):
    reply = ask(cmd, QUERY_TIMEOUT, expect=is_number_reply)
    if reply is None:
        raise TelloException('%s did not reply correctly' % cmd)
    return reply

# Query the current speed setting. Some firmware replies "100.0", so convert to float before int
def query_speed():
    global query_text
    speed = int(float(query_ask('speed?')))
    print('Current speed setting: %d cm/s' % speed)
    query_text = 'Speed: %d cm/s' % speed

# Query the remaining battery
def query_battery():
    global query_text
    battery = int(query_ask('battery?'))
    print('Battery remaining: %d%%' % battery)
    query_text = 'Battery?: %d%%' % battery

# Query the Tello's SDK version
def query_sdk():
    global query_text
    sdk = query_ask('sdk?')
    print('SDK version: %s' % sdk)
    query_text = 'SDK: %s' % sdk

def query_draw(img):
    if query_text:
        overlay(query_text, (255, 255, 0))  # color is (blue, green, red); (255, 255, 0) is cyan

register('query', draw=query_draw,
         actions=[action('1', 'sp', 'query speed setting', query_speed),
                  action('2', 'ba', 'query battery', query_battery),
                  action('3', 'sdk', 'query SDK version', query_sdk)])
# ==================== End of queries ====================
