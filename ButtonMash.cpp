#include "ButtonMash.h"



Mash::Mash()
{
	_buttonPressed = HIGH;
	_buttonReleased = LOW;
	_wasPressed = false;
	_wasReleased = false;
	debounceDelay = 30;
	doublePressInterval = 500;
	holdInterval = 2000;
	pressDownTime = 0;
	lastDebounceTime = 0;
	now = 0;
	CurrentState = UnPressed;
	LastState = UnPressed;
	lastButtonState = _buttonReleased;
	buttonState = _buttonReleased;
	PressUpCallback = NULL;
	PressDownCallback = NULL;
	DoublePressUpCallback = NULL;
	DoublePressDownCallback = NULL;
	TriplePressUpCallback = NULL;
	TriplePressDownCallback = NULL;
	PressAndHoldDownCallback = NULL;
	PressAndHoldUpCallback = NULL;
	UnpressCallback = NULL;
}

void Mash::Attach(int pin, bool isActiveLow)
{
	_pin = pin;
	if (isActiveLow)
	{
		_buttonPressed = LOW;
		_buttonReleased = HIGH;
	}
	buttonState = _buttonReleased;
	lastButtonState = _buttonReleased;
}

uint8_t Mash::Debounce() {
	
#if defined(BLOCKING_DEBOUNCE) && BLOCKING_DEBOUNCE == true
	uint8_t reading = digitalRead(_pin);

	if (reading != lastButtonState)
	{
		if(reading == _buttonPressed && lastButtonState == _buttonReleased){
			_wasReleased = false;
			_wasPressed = true;
			//Serial.println("was Pressed");
		}
		else if(reading == _buttonReleased && lastButtonState == _buttonPressed){
			_wasReleased = true;
			_wasPressed = false;
			//Serial.println("was Released");
		}
		else{
			_wasReleased = false;
			_wasPressed = false;
		}
		lastButtonState = reading;
		delay(debounceDelay);
		reading = digitalRead(_pin);
		if (reading == lastButtonState)
		{
			buttonState = reading;
		}
	}

	return buttonState;
#else
	uint8_t reading = digitalRead(_pin);
	if (reading != lastButtonState)
	{
		lastDebounceTime = millis();
	}

	if ((millis() - lastDebounceTime) > debounceDelay)
	{
		if (reading != buttonState)
		{
			buttonState = reading;
			if(reading == _buttonPressed){
				_wasReleased = false;
				_wasPressed = true;
				//Serial.println("was Pressed");
			}
			else if(reading == _buttonReleased){
				_wasReleased = true;
				_wasPressed = false;
				//Serial.println("was Released");
			}
		}
		else{
			_wasReleased = false;
			_wasPressed = false;
		}
	}

	lastButtonState = reading;

	return buttonState;
#endif
}

void Mash::Update()
{
	if (_pin == 255)
		return;
	LastState = CurrentState;
	//if(_wasPressed) Serial.println("pressed edge");
	//if(_wasReleased)Serial.println("released edge");
	now = millis();
	if (this->Debounce() == _buttonPressed)
	{
		// Serial.print("Current State = ");
		// Serial.println(CurrentState);
		// if (CurrentState == UnPressed || CurrentState == PressedDown || CurrentState == DoublePressedDown) {
		if(_wasPressed == true){
			//Serial.println("Entered Was Pressed Condition Update");
			if (now - pressDownTime < doublePressInterval) {
				if(CurrentState == PressedDown){
					CurrentState = DoublePressedDown;
				}
				else if(CurrentState == DoublePressedDown){
					CurrentState = TriplePressedDown;
				}
			}
			else{
				CurrentState = PressedDown;
			}
			pressDownTime = now;
		}
		else if (CurrentState == PressedDown && now - pressDownTime > holdInterval) {
			//Serial.println("Entered Pressed Hold Condition Update");
			CurrentState = PressAndHoldDown;
		}
	}
	else if(now - pressDownTime > doublePressInterval)
	{
		if (CurrentState == PressedDown) {
			CurrentState = PressedUp;
		}
		else if (CurrentState == PressAndHoldDown) {
			CurrentState = PressAndHoldUp;
		}
		else if (CurrentState == DoublePressedDown) {
			CurrentState = DoublePressedUp;
		}
		else if (CurrentState == TriplePressedDown) {
			CurrentState = TriplePressedUp;
		}
		else if (CurrentState != UnPressed)
		{
			//Serial.println("unpressed.");
			CurrentState = UnPressed;
		}
	}

	if (CurrentState != LastState) {
		switch (CurrentState)
		{
		case UnPressed:
			if (UnpressCallback != NULL)
				UnpressCallback();
			break;
		case PressedDown:
			if (PressDownCallback != NULL)
				PressDownCallback();
			break;
		case PressedUp:
			if (PressUpCallback != NULL)
				PressUpCallback();
			break;
		case DoublePressedDown:
			if (DoublePressDownCallback != NULL)
				DoublePressDownCallback();
			break;
		case DoublePressedUp:
			if (DoublePressUpCallback != NULL)
				DoublePressUpCallback();
			break;
		case TriplePressedDown:
			if (TriplePressDownCallback != NULL)
				TriplePressDownCallback();
			break;
		break;
		case TriplePressedUp:
			if (TriplePressUpCallback != NULL)
				TriplePressUpCallback();
			break;
		break;
		case PressAndHoldDown:
			if (PressAndHoldDownCallback != NULL)
				PressAndHoldDownCallback();
			break;
		case PressAndHoldUp:
			if (PressAndHoldUpCallback != NULL)
				PressAndHoldUpCallback();
			break;
		default:
			break;
		}
	}
}

// void Mash::PressedDown(){
// 	if(_pin == NULL)
// 		return;
	

// }


void Mash::DebounceDelay(uint16_t interval_millis)
{
	debounceDelay = interval_millis;
}

void Mash::HoldInterval(uint16_t interval_millis)
{
	holdInterval = interval_millis;
}

void Mash::DoublePressInterval(uint16_t interval_millis)
{
	doublePressInterval = interval_millis;
}

void Mash::OnPressDown(Callback callback)
{
	PressDownCallback = callback;
}

void Mash::OnPressUp(Callback callback)
{
	PressUpCallback = callback;
}

void Mash::OnDoublePressDown(Callback callback)
{
	DoublePressDownCallback = callback;
}

void Mash::OnDoublePressUp(Callback callback)
{
	DoublePressUpCallback = callback;
}

void Mash::OnTriplePressDown(Callback callback)
{
	TriplePressDownCallback = callback;
}

void Mash::OnTriplePressUp(Callback callback)
{
	TriplePressUpCallback = callback;
}

void Mash::OnPressAndHoldDown(Callback callback)
{
	PressAndHoldDownCallback = callback;
}

void Mash::OnPressAndHoldUp(Callback callback)
{
	PressAndHoldUpCallback = callback;
}

void Mash::OnUnpress(Callback callback)
{
	UnpressCallback = callback;
}

Simul::Simul(MashStates simulState)
{
	SimulState = simulState;
	simulLen = 0;
	simulFired = false;
	SimulCallback = NULL;
	for (uint8_t i = 0; i < (sizeof(Mashes) / sizeof(Mashes[0])); i++) {
		Mashes[i] = NULL;
	}
}

void Simul::Attach(Mash *mash)
{
  if (simulLen >= (sizeof(Mashes) / sizeof(Mashes[0]))) return;
  Mashes[simulLen] = mash;
  simulLen++;
  
}

void Simul::OnSimul(Callback callback)
{
	SimulCallback = callback;
}

void Simul::Update()
{
	if (simulLen == 0) {
		simulFired = false;
		return;
	}

	for (uint8_t i = 0; i < simulLen; i++)
	{
		Mash *m = Mashes[i];
		if (m == NULL || m->CurrentState != SimulState)
		{
//      Serial.print(i);
//      Serial.print("=");
//      Serial.println(m ? m->CurrentState : -1);
			simulFired = false;
			return;
		}
	}
	if (SimulCallback != NULL && !simulFired)
		SimulCallback();
	simulFired = true;
}

Combo::Combo(byte length)
{
	comboLen = length;
	previousPart = -1;
}

bool Combo::Part(int p)
{
	// out of range or sequence
	if (p > comboLen || previousPart + 1 != p)
	{
		previousPart = -1;
		return false;
	}

	previousPart = p;

	if (p == comboLen - 1)
	{
		previousPart = -1;
		if (ComboCallback != NULL)
			ComboCallback();
	}
	return true;
}

void Combo::OnCombo(Callback callback)
{
	ComboCallback = callback;
}


