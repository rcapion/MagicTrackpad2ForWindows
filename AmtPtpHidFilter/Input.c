// Input.c: Input handler routines

#include <Driver.h>
#include "Input.tmh"

VOID
PtpFilterInputProcessRequest(
	_In_ WDFDEVICE Device,
	_In_ WDFREQUEST Request
)
{
	NTSTATUS status;
	PDEVICE_CONTEXT deviceContext;

	deviceContext = PtpFilterGetContext(Device);
	status = WdfRequestForwardToIoQueue(Request, deviceContext->HidReadQueue);
	if (!NT_SUCCESS(status)) {
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_INPUT, "%!FUNC! WdfRequestForwardToIoQueue fails, status = %!STATUS!", status);
		WdfRequestComplete(Request, status);
		return;
	}

	// Match the transport reads to what is now queued. While the device is not
	// configured this is a no-op and the recovery path replenishes later.
	PtpFilterInputReplenishTransportRequests(Device);
}

VOID
PtpFilterWorkItemCallback(
	_In_ WDFWORKITEM WorkItem
)
{
	WDFDEVICE Device = WdfWorkItemGetParentObject(WorkItem);
	PtpFilterInputReplenishTransportRequests(Device);
}

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID
PtpFilterInputReplenishTransportRequests(
	_In_ WDFDEVICE Device
)
{
	PDEVICE_CONTEXT deviceContext;
	ULONG queuedRequests = 0;
	LONG outstandingReads;
	LONG deficit;

	deviceContext = PtpFilterGetContext(Device);

	// Only issue reads while DeviceConfigured is set: from device start, and again after
	// the recovery timer has reconfigured the device following a transport failure.
	if (deviceContext->DeviceConfigured != TRUE) {
		return;
	}

	// Invariant: one transport read in flight per upstream IOCTL_HID_READ_REPORT
	// waiting in HidReadQueue. Earlier recovery paths reissued exactly one read, so
	// every lost pairing permanently reduced the read depth HIDCLASS keeps (normally 2).
	//
	// No lock here on purpose: a synchronous completion inside WdfRequestSend can
	// complete the upstream request, which lets HIDCLASS send the next read back into
	// FilterEvtIoIntDeviceControl on this same thread. The interlocked counter is
	// enough: over-issue costs one dropped frame (that completion finds no queued
	// request and does not reissue), under-issue is corrected by the next upstream
	// request.
	WdfIoQueueGetState(deviceContext->HidReadQueue, &queuedRequests, NULL);
	outstandingReads = deviceContext->OutstandingTransportReads;
	deficit = (LONG) queuedRequests - outstandingReads;

	if (deficit > 1) {
		TraceEvents(TRACE_LEVEL_WARNING, TRACE_INPUT, "%!FUNC! Transport reads fell behind: queued = %lu, outstanding = %ld, issuing %ld",
			queuedRequests, outstandingReads, deficit);
	}

	while (deficit > 0) {
		// A failed issue has already armed the recovery timer or failed the device.
		if (!PtpFilterInputIssueTransportRequest(Device)) {
			break;
		}
		deficit--;
	}
}

_IRQL_requires_max_(DISPATCH_LEVEL)
BOOLEAN
PtpFilterInputIssueTransportRequest(
	_In_ WDFDEVICE Device
)
{
	NTSTATUS status;
	PDEVICE_CONTEXT deviceContext;

	WDF_OBJECT_ATTRIBUTES attributes;
	WDFREQUEST hidReadRequest;
	WDFMEMORY hidReadOutputMemory;
	PWORKER_REQUEST_CONTEXT requestContext;
	BOOLEAN requestStatus = FALSE;

	deviceContext = PtpFilterGetContext(Device);

	WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, WORKER_REQUEST_CONTEXT);
	attributes.ParentObject = Device;
	status = WdfRequestCreate(&attributes, deviceContext->HidIoTarget, &hidReadRequest);
	if (!NT_SUCCESS(status)) {
		// This can fail for Bluetooth devices. We will set up a 3 second timer for retry triage.
		// Typically this should not fail for USB transport.
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_DEVICE, "%!FUNC! WdfRequestCreate fails, status = %!STATUS!", status);
		deviceContext->DeviceConfigured = FALSE;
		WdfTimerStart(deviceContext->HidTransportRecoveryTimer, WDF_REL_TIMEOUT_IN_SEC(3));
		return FALSE;
	}

	status = WdfMemoryCreateFromLookaside(deviceContext->HidReadBufferLookaside, &hidReadOutputMemory);
	if (!NT_SUCCESS(status)) {
		// tbh if you fail here, something seriously went wrong...request a restart.
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_DEVICE, "%!FUNC! WdfMemoryCreateFromLookaside fails, status = %!STATUS!", status);
		WdfObjectDelete(hidReadRequest);
		WdfDeviceSetFailed(deviceContext->Device, WdfDeviceFailedAttemptRestart);
		return FALSE;
	}

	// Assign context information
	// And format HID read request.
	requestContext = WorkerRequestGetContext(hidReadRequest);
	requestContext->DeviceContext = deviceContext;
	requestContext->RequestMemory = hidReadOutputMemory;
	status = WdfIoTargetFormatRequestForInternalIoctl(deviceContext->HidIoTarget, hidReadRequest,
		IOCTL_HID_READ_REPORT, NULL, 0, hidReadOutputMemory, 0);
	if (!NT_SUCCESS(status)) {
		// tbh if you fail here, something seriously went wrong...request a restart.
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_DEVICE, "%!FUNC! WdfIoTargetFormatRequestForInternalIoctl fails, status = %!STATUS!", status);

		if (hidReadOutputMemory != NULL) {
			WdfObjectDelete(hidReadOutputMemory);
		}

		if (hidReadRequest != NULL) {
			WdfObjectDelete(hidReadRequest);
		}

		WdfDeviceSetFailed(deviceContext->Device, WdfDeviceFailedAttemptRestart);
		return FALSE;
	}

	// Set callback
	WdfRequestSetCompletionRoutine(hidReadRequest, PtpFilterInputRequestCompletionCallback, requestContext);

	// Count before sending: the completion routine, which decrements, can run before
	// WdfRequestSend returns.
	InterlockedIncrement(&deviceContext->OutstandingTransportReads);
	requestStatus = WdfRequestSend(hidReadRequest, deviceContext->HidIoTarget, NULL);
	if (!requestStatus) {
		// Not sent, so the completion routine will not run for this request.
		InterlockedDecrement(&deviceContext->OutstandingTransportReads);

		// Retry after 3 seconds, in case this is a transportation issue.
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_DEVICE, "%!FUNC! WdfRequestSend failed, status = %!STATUS!", WdfRequestGetStatus(hidReadRequest));
		deviceContext->DeviceConfigured = FALSE;
		WdfTimerStart(deviceContext->HidTransportRecoveryTimer, WDF_REL_TIMEOUT_IN_SEC(3));

		if (hidReadOutputMemory != NULL) {
			WdfObjectDelete(hidReadOutputMemory);
		}

		if (hidReadRequest != NULL) {
			WdfObjectDelete(hidReadRequest);
		}

		return FALSE;
	}

	return TRUE;
}

// Axis-aligned bounding box (PTP Width/Height, in X/Y logical units) of the Apple touch
// ellipse. TouchMajor/TouchMinor are the ellipse axes; << 2 maps them to X/Y units as Linux
// hid-magicmouse does. Orientation is 3-bit: 4 = major axis along Y, one step = 22.5 deg
// (measured on an MT2). The box is symmetric in the rotation sign, so only |k| matters.
static ULONG
AmtPtpIsqrt(
	_In_ ULONG v
)
{
	ULONG r = 0, bit = 1UL << 30;
	while (bit > v) bit >>= 2;
	while (bit) {
		if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
		else r >>= 1;
		bit >>= 2;
	}
	return r;
}

static VOID
AmtPtpMt2ContactBox(
	_In_ UCHAR TouchMajor,
	_In_ UCHAR TouchMinor,
	_In_ UCHAR Orientation,
	_Out_ USHORT* Width,
	_Out_ USHORT* Height
)
{
	// cos and sin of k * 22.5 degrees, scaled by 1024, for k = 0..4
	static const USHORT cosK[5] = { 1024, 946, 724, 392, 0 };
	static const USHORT sinK[5] = { 0, 392, 724, 946, 1024 };
	INT k = (INT)(Orientation & 7) - 4;
	ULONG a = (ULONG)(TouchMajor ? TouchMajor : 1) << 2;
	ULONG b = (ULONG)(TouchMinor ? TouchMinor : 1) << 2;
	ULONG ac, as, bc, bs, w, h;
	if (k < 0) k = -k;
	ac = (a * cosK[k] + 512) >> 10; as = (a * sinK[k] + 512) >> 10;
	bc = (b * cosK[k] + 512) >> 10; bs = (b * sinK[k] + 512) >> 10;
	w = AmtPtpIsqrt(as * as + bc * bc);  // X extent: major axis tilted away from Y
	h = AmtPtpIsqrt(ac * ac + bs * bs);  // Y extent
	*Width = (USHORT)(w ? w : 1);        // never zero while touching (spec)
	*Height = (USHORT)(h ? h : 1);
}

// TipSwitch of a Magic Trackpad 2 finger, from its State.
// 0x1 = Transition between states
// 0x2 = Floating finger
// 0x4 = Contact/Valid
// I've gotten 0x6 if I press on the trackpad and then keep my finger close
// Note: These values come from my MBP9,2. These also are valid on my MT2
static BOOLEAN
AmtPtpMt2IsTouching(
	_In_ UCHAR State,
	_In_ BOOLEAN IgnoreNearFingers
)
{
	return (IgnoreNearFingers == FALSE ? (State & 0x4) != 0 : (State >= 3 && State <= 5)) ? TRUE : FALSE;
}

// Frames a finger hidden by a right-button drag stays hidden after the button is released.
// The pad reports roughly every 11 ms while touched, so this is about a quarter of a second.
#define AMT_RIGHT_DRAG_UNHIDE_FRAMES 24

// Movement, in raw Apple X/Y units, that makes a finger the one a right-button drag follows.
// The pad is about 160 mm and 7600 units wide, so this is roughly 3 mm: more than a finger
// that only presses rolls, less than any deliberate drag.
#define AMT_RIGHT_DRAG_MOVE_THRESHOLD 150

// A click with two fingers on the pad is not always a two-finger click: one finger may be
// moving the pointer while the thumb comes down only to click. That stays a left click.
// It is told apart by when the fingers landed: for a two-finger click they land together
// (or have both been resting on the pad), for a thumb click one finger has just landed,
// clearly later than the other. Times in milliseconds.
#define AMT_RIGHT_DRAG_LANDED_TOGETHER_MS 150 // landed within this of each other: together
#define AMT_RIGHT_DRAG_JUST_LANDED_MS     500 // on the pad for less than this: just landed

// Two-finger right-button drag (TwoFingerRightDrag setting, off by default).
//
// Windows decides by itself that a press of the digitizer button (Button 1) with two
// contacts is a right click. What it does when the two fingers then move is up to its
// gesture engine and is not documented, so a right-button drag as on macOS cannot be
// relied on. With the setting on,
// the driver takes over that one gesture: a press that starts with exactly two fingers on
// the pad (see AMT_RIGHT_DRAG_LANDED_TOGETHER_MS for the exception) is reported as Button 3
// (the PTP "external secondary button") for as long as the
// pad stays pressed, and only one of the fingers is reported as touching, so Windows moves
// the pointer with the right button held instead of scrolling.
//
// The other fingers are reported with TipSwitch clear, as hovering fingers already are.
//
// The finger that is shown, and so moves the pointer, is chosen so that the pad can be held
// down with one finger (the thumb, say) while another one drags, lifts and continues, as
// with a left-button drag:
// - of the two fingers of the click, the one that moves first (by more than
//   AMT_RIGHT_DRAG_MOVE_THRESHOLD) is shown; if they move together it is just one of them,
// - a finger that lands while the pad is pressed takes over,
// - if the shown finger lifts while the pad stays pressed, another one takes over.
//
// After the release the hidden fingers stay hidden until they lift or until
// AMT_RIGHT_DRAG_UNHIDE_FRAMES frames have passed: a finger that reappears and lifts right
// away, as when both fingers leave the pad after a right click, could be taken for a tap.
//
// Returns the slots to hide in this frame. Call once per frame, before the contacts are
// translated and with all the fingers of the frame; ButtonPressed is the digitizer button
// after ButtonDisabled is applied, Timestamp the millisecond timestamp of the raw report.
static USHORT
AmtPtpMt2UpdateRightDrag(
	_Inout_ PDEVICE_CONTEXT DeviceContext,
	_In_reads_(FingerCount) const TRACKPAD_FINGER_TYPE5* Fingers,
	_In_ SIZE_T FingerCount,
	_In_ ULONG Timestamp,
	_In_ BOOLEAN ButtonPressed,
	_In_ BOOLEAN IgnoreNearFingers,
	_In_ BOOLEAN PalmRejection
)
{
	USHORT touchingSlots = 0, newSlots;
	UCHAR touchingCount = 0;
	UCHAR firstTouching = 0xFF, firstVisible = 0xFF, firstNew = 0xFF;
	SHORT curX[16] = { 0 }, curY[16] = { 0 };
	UCHAR slot;
	SIZE_T k;
	// The raw timestamp has 21 bits. A long gap means the pad was idle; the exact length
	// does not matter then.
	ULONG elapsedMs = (Timestamp - DeviceContext->RightDragPrevTimestamp) & 0x1FFFFF;
	USHORT newerMs = 0xFFFF, olderMs = 0;

	if (elapsedMs > 1000) elapsedMs = 1000;
	DeviceContext->RightDragPrevTimestamp = Timestamp;

	for (k = 0; k < FingerCount; k++) {
		if (AmtPtpMt2IsTouching((UCHAR)Fingers[k].State, IgnoreNearFingers) &&
			(!PalmRejection || Fingers[k].Finger != 6)) {
			USHORT slotBit;
			slot = (UCHAR)Fingers[k].Id; // 4 bits
			slotBit = (USHORT)(1u << slot);
			curX[slot] = (SHORT)(Fingers[k].AbsoluteX << 3) >> 3; // sign extend, as the caller does
			curY[slot] = (SHORT)(Fingers[k].AbsoluteY << 3) >> 3;
			if (firstTouching == 0xFF) firstTouching = slot;
			if (firstVisible == 0xFF && (DeviceContext->RightDragHiddenSlots & slotBit) == 0) firstVisible = slot;
			if ((DeviceContext->RightDragPrevTouchingSlots & slotBit) == 0) {
				if (firstNew == 0xFF) firstNew = slot;
				DeviceContext->RightDragDownMs[slot] = 0;
			}
			else {
				ULONG downMs = DeviceContext->RightDragDownMs[slot] + elapsedMs;
				DeviceContext->RightDragDownMs[slot] = (USHORT)(downMs > 60000 ? 60000 : downMs);
			}
			if (DeviceContext->RightDragDownMs[slot] < newerMs) newerMs = DeviceContext->RightDragDownMs[slot];
			if (DeviceContext->RightDragDownMs[slot] > olderMs) olderMs = DeviceContext->RightDragDownMs[slot];
			touchingSlots |= slotBit;
			touchingCount++;
		}
	}

	newSlots = touchingSlots & (USHORT)~DeviceContext->RightDragPrevTouchingSlots;
	DeviceContext->RightDragPrevTouchingSlots = touchingSlots;

	// A hidden finger that lifts comes back as a new, visible contact.
	DeviceContext->RightDragHiddenSlots &= touchingSlots;

	if (!ButtonPressed) {
		DeviceContext->RightDragActive = FALSE;
	}
	else if (!DeviceContext->PrevIsButtonClicked && touchingCount == 2 &&
		!(newerMs < AMT_RIGHT_DRAG_JUST_LANDED_MS && olderMs - newerMs > AMT_RIGHT_DRAG_LANDED_TOGETHER_MS)) {
		// Decided on the press edge only, as Windows does for its own right click: a
		// finger that lands while the pad is already pressed keeps the left-button drag.
		// So does a finger that has just landed next to one already on the pad: that is
		// the thumb clicking while another finger moves the pointer.
		DeviceContext->RightDragActive = TRUE;
		DeviceContext->RightDragSettled = FALSE;
		DeviceContext->RightDragSlot = 0xFF;
		newSlots = 0; // the two fingers of the click are not "landing during the drag"
		for (slot = 0; slot < 16; slot++) {
			DeviceContext->RightDragOriginX[slot] = curX[slot];
			DeviceContext->RightDragOriginY[slot] = curY[slot];
		}
	}

	if (DeviceContext->RightDragActive) {
		if (newSlots != 0) {
			// A finger that lands during the drag takes over: the pad is being held down
			// by another finger while this one moves the pointer.
			DeviceContext->RightDragSlot = firstNew;
			DeviceContext->RightDragSettled = TRUE;
		}
		else if (DeviceContext->RightDragSlot == 0xFF || (touchingSlots & (USHORT)(1u << DeviceContext->RightDragSlot)) == 0) {
			// Nobody is shown yet, or the shown finger has lifted. Prefer a finger that
			// Windows already sees, so that no contact has to reappear.
			DeviceContext->RightDragSlot = firstVisible != 0xFF ? firstVisible : firstTouching;
		}

		if (!DeviceContext->RightDragSettled) {
			// Until one of the fingers of the click has moved, it is open which of them
			// drags and which only holds the pad down. The first to move decides.
			LONG best = 0;
			UCHAR bestSlot = 0xFF;

			for (slot = 0; slot < 16; slot++) {
				if (touchingSlots & (USHORT)(1u << slot)) {
					LONG dx = (LONG)curX[slot] - DeviceContext->RightDragOriginX[slot];
					LONG dy = (LONG)curY[slot] - DeviceContext->RightDragOriginY[slot];
					LONG d;
					if (dx < 0) dx = -dx;
					if (dy < 0) dy = -dy;
					d = dx > dy ? dx : dy;
					// On a tie the finger already shown stays
					if (d > best || (d == best && slot == DeviceContext->RightDragSlot)) { best = d; bestSlot = slot; }
				}
			}

			if (best > AMT_RIGHT_DRAG_MOVE_THRESHOLD) {
				DeviceContext->RightDragSlot = bestSlot;
				DeviceContext->RightDragSettled = TRUE;
			}
		}

		DeviceContext->RightDragHiddenSlots = touchingSlots;
		if (DeviceContext->RightDragSlot != 0xFF) {
			DeviceContext->RightDragHiddenSlots &= (USHORT)~(1u << DeviceContext->RightDragSlot);
		}
		DeviceContext->RightDragUnhideFrames = AMT_RIGHT_DRAG_UNHIDE_FRAMES;
	}
	else if (DeviceContext->RightDragHiddenSlots != 0) {
		if (DeviceContext->RightDragUnhideFrames > 0) DeviceContext->RightDragUnhideFrames--;
		if (DeviceContext->RightDragUnhideFrames == 0) DeviceContext->RightDragHiddenSlots = 0;
	}

	return DeviceContext->RightDragHiddenSlots;
}

static
VOID
PtpFilterInputParseMT2Report(
	_In_ PUCHAR Buffer,
	_In_ SIZE_T BufferLength,
	_In_ PDEVICE_CONTEXT DeviceContext
)
{
	NTSTATUS status;

	WDFREQUEST ptpRequest;
	WDFMEMORY  ptpRequestMemory;
	PTP_REPORT ptpOutputReport;
	PDRIVER_CONTEXT driverContext;
	WDFDRIVER driver;

	const TRACKPAD_REPORT_TYPE5* mt_report;
	const TRACKPAD_FINGER_TYPE5* f;
	SIZE_T raw_n;
	INT x, y = 0;
	UINT32 timestamp;
	USHORT hiddenSlots = 0;
	
	driver = WdfGetDriver();
	if (driver == NULL)
	{
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_INPUT, "%!FUNC! driver == NULL");
		return;
	}
	driverContext = PtpFilterDriverGetContext(driver);

	mt_report = (const TRACKPAD_REPORT_TYPE5*)Buffer;

	// Pre-flight check 1: the response size should be sane
	if (BufferLength < sizeof(TRACKPAD_REPORT_TYPE5) ||
		(BufferLength - sizeof(TRACKPAD_REPORT_TYPE5)) % sizeof(TRACKPAD_FINGER_TYPE5) != 0)
	{
		TraceEvents(TRACE_LEVEL_INFORMATION, TRACE_INPUT, "%!FUNC! Malformed input received. Length = %llu. Attempt to reconfigure the device.", BufferLength);
		WdfTimerStart(DeviceContext->HidTransportRecoveryTimer, WDF_REL_TIMEOUT_IN_SEC(3));
		return;
	}

	// Retrieve PTP output 
	status = WdfIoQueueRetrieveNextRequest(DeviceContext->HidReadQueue, &ptpRequest);
	if (!NT_SUCCESS(status))
	{
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_INPUT, "%!FUNC! WdfIoQueueRetrieveNextRequest failed with %!STATUS!", status);
		return;
	}

	timestamp = (mt_report->TimestampHigh << 5) | mt_report->TimestampLow;

	// Clear the whole report so the contact slots beyond ContactCount do not
	// carry stack data.
	RtlZeroMemory(&ptpOutputReport, sizeof(ptpOutputReport));

	// Report header
	ptpOutputReport.ReportID = REPORTID_MULTITOUCH;
	ptpOutputReport.IsButtonClicked = (UCHAR) mt_report->Button;
	ptpOutputReport.ScanTime = (USHORT) timestamp * 10;

	if (driverContext->ButtonDisabled)
		ptpOutputReport.IsButtonClicked = 0;

	// Report required content
	// Touch
	raw_n = (BufferLength - sizeof(TRACKPAD_REPORT_TYPE5)) / sizeof(TRACKPAD_FINGER_TYPE5);

	// Release pointer-lock state for slots that are not in this frame. A locked slot
	// (Id with the MSB set) is normally released by a later frame that still carries
	// the slot with TipSwitch clear. If the contact simply disappears (Bluetooth packet
	// loss, or the pad dropping the slot) the entry would stay locked forever and the
	// next finger reusing that slot id would be reported at the stale X/Y until lifted.
	// A frame with no contacts therefore releases both entries.
	{
		USHORT presentSlots = 0;
		size_t k;

		for (k = 0; k < raw_n; k++) {
			presentSlots |= (USHORT)(1u << mt_report->Fingers[k].Id);
		}

		for (k = 0; k < 2; k++) {
			PPTP_REPORT_AUX aux = !k ? &DeviceContext->PrevPtpReportAux1 : &DeviceContext->PrevPtpReportAux2;

			if (aux->Id != (UINT32)-1 && (presentSlots & (USHORT)(1u << (aux->Id & 0xF))) == 0) {
				TraceEvents(TRACE_LEVEL_INFORMATION, TRACE_INPUT, "%!FUNC! Slot %lu absent from frame, releasing pointer-lock entry (Id 0x%08lx)", (ULONG)(aux->Id & 0xF), (ULONG)aux->Id);
				aux->Id = (UINT32)-1;
				aux->TipSwitch = 0;
			}
		}
	}

	// Before raw_n is clamped: a hidden finger past the fifth contact is still on the pad.
	if (driverContext->TwoFingerRightDrag) {
		hiddenSlots = AmtPtpMt2UpdateRightDrag(DeviceContext, mt_report->Fingers, raw_n, timestamp,
			ptpOutputReport.IsButtonClicked ? TRUE : FALSE, driverContext->IgnoreNearFingers, driverContext->PalmRejection);
	}
	else {
		// The setting can be turned off while the driver runs; leave no gesture behind.
		DeviceContext->RightDragActive = FALSE;
		DeviceContext->RightDragHiddenSlots = 0;
	}

	if (raw_n >= PTP_MAX_CONTACT_POINTS) raw_n = PTP_MAX_CONTACT_POINTS;
	ptpOutputReport.ContactCount = (UCHAR) raw_n;
	for (size_t i = 0; i < raw_n; i++) {
		f = &mt_report->Fingers[i];

		// Sign extend
		x = (SHORT)(f->AbsoluteX << 3) >> 3;
		y = -(SHORT)(f->AbsoluteY << 3) >> 3;
		x = (x - DeviceContext->X.min) > 0 ? (x - DeviceContext->X.min) : 0;
		y = (y - DeviceContext->Y.min) > 0 ? (y - DeviceContext->Y.min) : 0;

		// Optional movement inversion: when the trackpad is used upside-down (USB-C port
		// facing the opposite way), mirror X and Y so the reported movement follows the finger.
		if (driverContext->InvertMovement) {
			x = (DeviceContext->X.max - DeviceContext->X.min) - x;
			y = (DeviceContext->Y.max - DeviceContext->Y.min) - y;
			if (x < 0) x = 0;
			if (y < 0) y = 0;
		}

		ptpOutputReport.Contacts[i].ContactID = f->Id;

		ptpOutputReport.Contacts[i].TipSwitch = AmtPtpMt2IsTouching((UCHAR)f->State, driverContext->IgnoreNearFingers) &&
			(hiddenSlots & (USHORT)(1u << f->Id)) == 0;

		// The Microsoft spec says reject any input larger than 25mm. This is not ideal
		// for Magic Trackpad 2 - so we raised the threshold a bit higher.
		// Or maybe I used the wrong unit? IDK
		//CHAR valid_size = ((SHORT)(f->TouchMinor) << 1) < 345 && ((SHORT)(f->TouchMinor) << 1) < 345;

		// 1 = thumb, 2 = index, etc etc
		// 6 = palm on MT2, 7 = palm on my MBP9,2 (why are these different?)
		//CHAR valid_finger = f->Finger != 6;
		ptpOutputReport.Contacts[i].Confidence = driverContext->PalmRejection == FALSE ? TRUE : f->Finger != 6; // valid_size && valid_finger;

#define UINT32_SET_MSB(v) ((UINT32)v | ((UINT32)1 << 31))

		// A right-button drag moves the pointer with a finger that is also clicking, so it
		// overrides IgnoreButtonFinger, including a lock that finger already holds.
		if (DeviceContext->RightDragActive && f->Id == DeviceContext->RightDragSlot) {
			if (DeviceContext->PrevPtpReportAux1.Id == UINT32_SET_MSB(f->Id)) DeviceContext->PrevPtpReportAux1.Id = f->Id;
			if (DeviceContext->PrevPtpReportAux2.Id == UINT32_SET_MSB(f->Id)) DeviceContext->PrevPtpReportAux2.Id = f->Id;
		}

		PPTP_REPORT_AUX prev_contact = NULL;
		if (
			DeviceContext->PrevPtpReportAux1.Id != UINT32_SET_MSB(f->Id) &&
			DeviceContext->PrevPtpReportAux2.Id != UINT32_SET_MSB(f->Id) &&
			((driverContext->IgnoreButtonFinger == FALSE || DeviceContext->RightDragActive) ? TRUE : (!DeviceContext->PrevIsButtonClicked || !ptpOutputReport.IsButtonClicked)) &&
			(driverContext->StopPressure == 0xffffffff ? TRUE : f->Pressure > driverContext->StopPressure) &&
			(driverContext->StopSize == 0xffffffff ? TRUE : f->Size > driverContext->StopSize)
		)
		{
			PPTP_REPORT_AUX contact;

			if (DeviceContext->PrevPtpReportAux1.Id == f->Id)
				contact = &DeviceContext->PrevPtpReportAux1;
			else if (DeviceContext->PrevPtpReportAux2.Id == f->Id)
				contact = &DeviceContext->PrevPtpReportAux2;
			else if (!DeviceContext->PrevPtpReportAux1.TipSwitch)
				contact = &DeviceContext->PrevPtpReportAux1;
			else
				contact = &DeviceContext->PrevPtpReportAux2;

			contact->X = (USHORT)x;
			contact->Y = (USHORT)y;
			contact->Id = f->Id;
			contact->TipSwitch = ptpOutputReport.Contacts[i].TipSwitch;
		}
		else // lock the pointer:
		{
			size_t j;
			for (j = 0; j < 2; j++)
			{
				PPTP_REPORT_AUX contact = !j ? &DeviceContext->PrevPtpReportAux1 : &DeviceContext->PrevPtpReportAux2;

				if (contact->Id == f->Id || contact->Id == UINT32_SET_MSB(f->Id))
				{
					contact->TipSwitch = ptpOutputReport.Contacts[i].TipSwitch;

					if (contact->TipSwitch)
					{
						prev_contact = contact;
						contact->Id = UINT32_SET_MSB(contact->Id);
					}
					else
					{
						contact->Id = (UINT32)-1;
					}
				}
			}
		}
		ptpOutputReport.Contacts[i].X = prev_contact ? prev_contact->X : (USHORT)x;
		ptpOutputReport.Contacts[i].Y = prev_contact ? prev_contact->Y : (USHORT)y;

		// Optional PTP usages: contact box in X/Y units (zero only on an "up" report, per spec),
		// per-contact pressure, and the Mechanical Force total; then the vendor extras.
		if (ptpOutputReport.Contacts[i].TipSwitch) {
			USHORT width, height; // locals: the report is packed, field addresses may be unaligned
			AmtPtpMt2ContactBox(f->TouchMajor, f->TouchMinor, (UCHAR)f->Orientation, &width, &height);
			ptpOutputReport.Contacts[i].Width = width;
			ptpOutputReport.Contacts[i].Height = height;
		}
		ptpOutputReport.Contacts[i].Pressure = f->Pressure;
		ptpOutputReport.MechanicalForce += f->Pressure;
		ptpOutputReport.Contacts[i].Size = f->Size;
		ptpOutputReport.Contacts[i].TouchMajor = f->TouchMajor;
		ptpOutputReport.Contacts[i].TouchMinor = f->TouchMinor;
		ptpOutputReport.Contacts[i].Orientation = (UCHAR)f->Orientation;
		ptpOutputReport.Contacts[i].Finger = (UCHAR)f->Finger;
		ptpOutputReport.Contacts[i].State = (UCHAR)f->State;

#undef UINT32_SET_MSB
	}
	
	DeviceContext->PrevIsButtonClicked = ptpOutputReport.IsButtonClicked;

	// PrevIsButtonClicked keeps the state of the physical button; only the report changes.
	if (DeviceContext->RightDragActive)
		ptpOutputReport.IsButtonClicked = PTP_BUTTON_EXTERNAL_SECONDARY;

	status = WdfRequestRetrieveOutputMemory(ptpRequest, &ptpRequestMemory);
	if (!NT_SUCCESS(status))
	{
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_INPUT, "%!FUNC! WdfRequestRetrieveOutputBuffer failed with %!STATUS!", status);
		WdfRequestComplete(ptpRequest, status);
		return;
	}

	status = WdfMemoryCopyFromBuffer(ptpRequestMemory, 0, (PVOID)&ptpOutputReport, sizeof(PTP_REPORT));
	if (!NT_SUCCESS(status))
	{
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_INPUT, "%!FUNC! WdfMemoryCopyFromBuffer failed with %!STATUS!", status);
		WdfRequestComplete(ptpRequest, status);
		WdfDeviceSetFailed(DeviceContext->Device, WdfDeviceFailedAttemptRestart);
		return;
	}

	WdfRequestSetInformation(ptpRequest, sizeof(PTP_REPORT));
	WdfRequestComplete(ptpRequest, status);
}

static
VOID
PtpFilterInputParseReport(
	_In_ PUCHAR Buffer,
	_In_ SIZE_T BufferLength,
	_In_ PDEVICE_CONTEXT DeviceContext
)
{
	UCHAR reportId = Buffer[0];

	switch (reportId) {
	case 0x2: // Mouse report
		// USB devices have mouse reports prepended, so skip over it to get to next input report
		if (BufferLength > sizeof(MOUSE_REPORT))
		{
			Buffer += sizeof(MOUSE_REPORT);
			BufferLength -= sizeof(MOUSE_REPORT);
			PtpFilterInputParseReport(Buffer, BufferLength, DeviceContext);
		}
		else
		{
			TraceEvents(TRACE_LEVEL_WARNING, TRACE_INPUT,
				"%!FUNC! Mouse Packet - Setting Wellspring mode");
			WdfTimerStart(DeviceContext->HidTransportRecoveryTimer, WDF_REL_TIMEOUT_IN_SEC(3));
		}
		break;

	case 0x31: // MT2 report
		PtpFilterInputParseMT2Report(Buffer, BufferLength, DeviceContext);
		break;

	case 0xF7: // Two packets in one (0xF7, pkt 1 len, <pkt 1>, <pkt 2>)
	case 0xFC: // Part one of large packet
	case 0xFE: // Part two of large packet
	case 0x90: // Battery status
	default:
		TraceEvents(TRACE_LEVEL_INFORMATION, TRACE_INPUT,
			"%!FUNC! Unhandled packet (Report ID: 0x%x)", reportId);
		WdfWorkItemEnqueue(DeviceContext->HidTransportRecoveryWorkItem);
		break;
	}
}

VOID
PtpFilterInputRequestCompletionCallback(
	_In_ WDFREQUEST Request,
	_In_ WDFIOTARGET Target,
	_In_ PWDF_REQUEST_COMPLETION_PARAMS Params,
	_In_ WDFCONTEXT Context
)
{
	PWORKER_REQUEST_CONTEXT requestContext;
	PDEVICE_CONTEXT deviceContext;

	size_t responseLength;
	PUCHAR responseBuffer;

	UNREFERENCED_PARAMETER(Target);
	
	requestContext = (PWORKER_REQUEST_CONTEXT)Context;
	deviceContext = requestContext->DeviceContext;
	WDFMEMORY finishedMemory = requestContext->RequestMemory;

	// This read is no longer in flight. Decrement first so a replenish triggered from
	// this routine (recovery work item) sees the right count.
	InterlockedDecrement(&deviceContext->OutstandingTransportReads);

	responseLength = WdfRequestGetInformation(Request);
    if (!NT_SUCCESS(Params->IoStatus.Status) || responseLength > REPORT_BUFFER_SIZE) {
        TraceEvents(TRACE_LEVEL_WARNING, TRACE_INPUT, "Transport read: %!STATUS!, length=%Iu", Params->IoStatus.Status, responseLength);
        responseLength = 0;
    }
	responseBuffer = WdfMemoryGetBuffer(Params->Parameters.Ioctl.Output.Buffer, NULL);

	// Pre-flight check 0: Right now we only have Magic Trackpad 2 (BT and USB)
	if (deviceContext->VendorID != HID_VID_APPLE_USB && deviceContext->VendorID != HID_VID_APPLE_BT) {
		TraceEvents(TRACE_LEVEL_ERROR, TRACE_INPUT, "%!FUNC! Unsupported device entered this routine");
		WdfDeviceSetFailed(deviceContext->Device, WdfDeviceFailedNoRestart);
		goto cleanup;
	}

	// Pre-flight check 1: if size is 0, this is not something we need. Ignore the read, and issue next request.
	if (responseLength <= 0) {
		WdfWorkItemEnqueue(requestContext->DeviceContext->HidTransportRecoveryWorkItem);
		goto cleanup;
	}

	PtpFilterInputParseReport(responseBuffer, responseLength, deviceContext);

cleanup:
	WdfObjectDelete(Request);
	if (finishedMemory != NULL) {
		WdfObjectDelete(finishedMemory);
	}

	// We don't issue new request here (unless it's a spurious request - which is handled earlier) to
	// keep the request pipe go through one-way.
}
