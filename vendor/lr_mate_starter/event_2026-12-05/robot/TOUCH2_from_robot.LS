<html>
<head>
<meta http-equiv="Cache-Control" content="no-cache">
<meta http-equiv="Cache-Control" content="no-store">
<meta http-equiv="Pragma" content="no-cache">
<meta http-equiv="Content-Type" content="text/html; charset=iso-8859-1">
<title> ROBOT (robot) Homepage </title>


<script language=javascript>
<!--
var openSetupWin = null;
var openLogWin = null;
var openRuntimeWin = null;
var clientSetupObj = null;

function CenterPopup(URL, width, height) {
  try {
    if (!clientSetupObj) { //not created yet
      clientSetupObj = new ActiveXObject("VisionWebControls.VWCClientSetupObject");
      clientSetupObj.Environment("FANUC_LANG") = "eg";
    }
  }
  catch (err) {
    //ignore errors
  }
  var left = (screen.width-width)/2;
  if (left < 0) {
    left = 0;
  }
  var top = (screen.height-height)/2;
  if (top < 0) {
    top = 0;
  }
  var features='"toolbar=no, location=no, status=no, menubar=no, scrollbars=no, resizable=yes, ' +
      'width=' + width + ', ' +
      'height=' + height + ', ' +
      'top=' + top + ', ' + //
      'left=' + left + '"';
  var popup = window.open(URL, "_blank", features, false);
  if (popup == null) {
    alert("Please enable pop-up windows in Internet Explorer.");
  }
  else {
    popup.focus()
  }
  return popup;
}

////////////////////////////////////////////////////////////////////////////////
// Open Vision Setup
////////////////////////////////////////////////////////////////////////////////
function OpenVisionSetup() {
  try {
    if (openSetupWin && !openSetupWin.closed) {
      // already open
      openSetupWin.focus();
      return;
    }
  } catch (err) {
  }
  var mobj = null;
  try {
    mobj = new ActiveXObject("VisionWebControls.VWCInfo");
  } catch (err) {
    openSetupWin = CenterPopup("/FRH/VISION/VSINST.STM?_page=VSSET.HTM&_vnum=", 1024, 520);
    return;
  }
  openSetupWin = CenterPopup("/FRH/VISION/VSSET.HTM", 1024, 520);
}

////////////////////////////////////////////////////////////////////////////////
// Open Vision Log
////////////////////////////////////////////////////////////////////////////////
function OpenVisionLog() {
  try {
    if (openLogWin && !openLogWin.closed) {
      // already open
      openLogWin.focus();
      return;
    }
  } catch (err) {
  }
  var mobj = null;
  try {
    mobj = new ActiveXObject("VisionWebControls.VWCInfo");
  } catch (err) {
    openLogWin = CenterPopup("/FRH/VISION/VSINST.STM?_page=VLFRMN.STM&_vnum=", 704, 528);
    return;
  }
  openLogWin = CenterPopup("/FRH/VISION/VLFRMN.STM", 704, 528);
}

////////////////////////////////////////////////////////////////////////////////
// Open Vision Runtime
////////////////////////////////////////////////////////////////////////////////
function OpenVisionRuntime() {
  try {
    if (openRuntimeWin && !openRuntimeWin.closed) {
      // already open
      openRuntimeWin.focus();
      return;
    }
  } catch (err) {
  }
  var mobj = null;
  try {
    mobj = new ActiveXObject("VisionWebControls.VWCInfo");
  } catch (err) {
    openRuntimeWin = CenterPopup("/FRH/VISION/VSINST.STM?_page=VREMAN.STM&_vnum=", 704, 400);
    return;
  }
  openRuntimeWin = CenterPopup("/FRH/VISION/VREMAN.STM", 704, 400);
}
//-->
</script>



  <!--COLD START ONLY-->
<!--Jog in Auto Mode -->


</head>
<BODY bgcolor= #FFF9e3>

<table width="100%" border="2">
  <tr>
  <td>
  <table width="100%" bgcolor=#FFFFCC>
  <tr>
  <td align=left valign=middle><img src="/frs/rws_left.png"></td>
  <td align=center valign=middle><strong><font color=#e60000 size=6>
                WEB SERVER</font><br>
        <font color=black size=3>
                Hostname: ROBOT<br>
                Robot No: YH57419   <br>
                File Name: /MD/TOUCH2.LS<br>
                Date:  26/12/04
                Time: 23:12:08
        </font></strong></td>
  <td align=right valign=middle><img src="/frs/rws_rght.png"></td>
  </tr>
  </table>
  </td>
  </tr>
</table>
<PRE>
<XMP>
/PROG  TOUCH2
/ATTR
OWNER		= MNEDITOR;
COMMENT		= "";
PROG_SIZE	= 894;
CREATE		= DATE 26-12-04  TIME 22:37:06;
MODIFIED	= DATE 26-12-04  TIME 23:06:56;
FILE_NAME	= TOUCH;
VERSION		= 0;
LINE_COUNT	= 40;
MEMORY_SIZE	= 1366;
PROTECT		= READ_WRITE;
TCD:  STACK_SIZE	= 0,
      TASK_PRIORITY	= 50,
      TIME_SLICE	= 0,
      BUSY_LAMP_OFF	= 0,
      ABORT_REQUEST	= 0,
      PAUSE_REQUEST	= 0;
DEFAULT_GROUP	= 1,*,*,*,*;
CONTROL_CODE	= 00000000 00000000;
/APPL
/APPL
/MN
   1:  R[10]=0    ;
   2:  LBL[1] ;
   3:  WAIT R[10]=1    ;
   4:  IF R[11]<(-505),JMP LBL[90] ;
   5:  IF R[11]>105,JMP LBL[90] ;
   6:  IF R[12]<185,JMP LBL[90] ;
   7:  IF R[12]>695,JMP LBL[90] ;
   8:  IF R[13]<0,JMP LBL[90] ;
   9:  IF R[13]>150,JMP LBL[90] ;
  10:  IF R[14]<0,JMP LBL[90] ;
  11:  IF R[14]>2,JMP LBL[90] ;
  12:  IF R[15]<(-90),JMP LBL[90] ;
  13:  IF R[15]>90,JMP LBL[90] ;
  14:  PR[20]=PR[21]    ;
  15:  PR[20,1]=R[11]    ;
  16:  PR[20,2]=R[12]    ;
  17:  PR[20,3]=PR[21,3]+R[13]    ;
  18:  PR[20,6]=PR[21,6]+R[15]    ;
  19:L PR[20] 100mm/sec FINE    ;
  20:  IF R[14]=1,JMP LBL[30] ;
  21:  IF R[14]=2,JMP LBL[40] ;
  22:  RO[3]=OFF ;
  23:  RO[2]=OFF ;
  24:  JMP LBL[50] ;
  25:  LBL[30] ;
  26:  RO[2]=OFF ;
  27:  RO[3]=ON ;
  28:  WAIT    .30(sec) ;
  29:  JMP LBL[50] ;
  30:  LBL[40] ;
  31:  RO[3]=OFF ;
  32:  RO[2]=ON ;
  33:  WAIT    .30(sec) ;
  34:  RO[2]=OFF ;
  35:  LBL[50] ;
  36:  R[10]=2    ;
  37:  JMP LBL[1] ;
  38:  LBL[90] ;
  39:  R[10]=9    ;
  40:  JMP LBL[1] ;
/POS
/END

</XMP></PRE>
</BODY>
</HTML>

