from repair_common import *
r=connect();r.Render(False);r.TIMEOUT=180;r.COM.settimeout(180)
capture(r,'05_RA1_Gripper_Connected.png',transl(0,0,-850)*rotx(-.6)*transl(-1600,-600,-1450))
capture(r,'06_Current_FR5_Right_Overview.png',transl(0,0,-3700)*rotx(-.45)*transl(-2150,-200,-850))
r.Save(str(ROOT/'Group14_3Robot_Repaired.rdk'),station(r));r.Render(True);r.Disconnect();print('SCREENSHOTS_SAVED',flush=True)
