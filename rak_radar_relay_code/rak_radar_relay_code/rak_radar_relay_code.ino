#define max_buf 51
#define Buffer_Size 254
#define wd_timer 8000
uint8_t packet_index=0;
uint8_t payload[max_buf];
char Buff[Buffer_Size];
uint8_t rcv_data[Buffer_Size];
uint8_t rcvd_buffer=0;
bool rx_done = false;
double myFreq = 865000000;
uint16_t sf = 7, bw = 125, cr = 1, preamble = 8, txPower = 22;
#define RELAY PA9
#define CMD_LOC 100
void recv_cb(rui_lora_p2p_recv_t data)
{
    // char Recv_Buffer[254]; // Extra byte for null-terminator
  
    
    if (data.BufferSize == 0) {
        Serial.println("Empty buffer.");
        return;
    }

    // rx_done = true;
    sprintf(Buff, "Incoming message, length: %d, RSSI: %d, SNR: %d",
  	    data.BufferSize, data.Rssi, data.Snr);
    Serial.println(Buff);
    hexDump(data.Buffer, data.BufferSize);
    rx_done = true;

    for (uint16_t i = 0; i < data.BufferSize; i++) {

      rcv_data[i]=data.Buffer[i];
    }
    rcvd_buffer=data.BufferSize;   
    Serial.print("Received Data as String: ");
    for(int i=0;i<rcvd_buffer;i++)
    {
      Serial.printf("%02X",rcv_data[i]);
    }  

    Serial.println();
    Serial.print("Received Data Size: ");
    Serial.println(rcvd_buffer);     
}

void Process_payload(void)
{
  int j=0;
  uint8_t cmd=10;
  if(rcv_data[j]==111)
  {   
    digitalWrite(RELAY, HIGH);
    cmd=1;
    api.system.flash.set(CMD_LOC, (uint8_t *)&cmd,sizeof(cmd)); 
    payload[j++] = 'A';
    payload[j++] = 'C';
    payload[j++] = 'K';
    payload[j++] = '_';
    payload[j++] = 'O';
    payload[j++] = 'N';
    payload[j++] = 'N';    
    packet_index=j;
  }
  if(rcv_data[j]==100)
  {
    digitalWrite(RELAY, LOW); 
    cmd=10;
    api.system.flash.set(CMD_LOC, (uint8_t *)&cmd,sizeof(cmd)); 
    payload[j++] = 'A';
    payload[j++] = 'C';
    payload[j++] = 'K';
    payload[j++] = '_';
    payload[j++] = 'O';
    payload[j++] = 'F';
    payload[j++] = 'F';   
    packet_index=j; 
  }
  uplink_routine();
}
void send_cb(void)
{
   Serial.println("Send Success");
}

void cad_cb(bool detect) {
	if(detect)
  {
		Serial.println("detected Activity");
  }
	else{
		Serial.println("no Activity");
  }
}
void uplink_routine()
{
   // Append PKT_CNT
   //  payload+=String(Pkt_Cnt)+String(Rsp_Cnt);


   Serial.print("payload:"); // Print the resulting payload for verification
   for(int i=0;i<packet_index;i++)
   {
    Serial.print(payload[i]);
   }
   Serial.println();
   randomSeed(analogRead(PB4)*10);
   uint32_t Delay=random(3000);
   delay(Delay);
   bool send_result = false;
   while (!send_result) 
   {
      send_result = api.lora.psend(packet_index,(uint8_t*)&payload,true);
      Serial.printf("P2P send %s\r\n", send_result ? "Success" : "Fail");
   }
  //  payload=" ";
}

void hexDump(uint8_t * buf, uint16_t len)
{
    char alphabet[17] = "0123456789abcdef";
    Serial.print(F("   +------------------------------------------------+ +----------------+\r\n"));
    Serial.print(F("   |.0 .1 .2 .3 .4 .5 .6 .7 .8 .9 .a .b .c .d .e .f | |      ASCII     |\r\n"));
    for (uint16_t i = 0; i < len; i += 16) {
        if (i % 128 == 0)
            Serial.print(F("   +------------------------------------------------+ +----------------+\r\n"));
        char s[] = "|                                                | |                |\r\n";
        uint8_t ix = 1, iy = 52;
        for (uint8_t j = 0; j < 16; j++) {
            if (i + j < len) {
  	            uint8_t c = buf[i + j];
  	            s[ix++] = alphabet[(c >> 4) & 0x0F];
  	            s[ix++] = alphabet[c & 0x0F];
  	            ix++;
  	            if (c > 31 && c < 128)
  	                s[iy++] = c;
  	            else
  	                s[iy++] = '.';
            }
        }
        uint8_t index = i / 16;
        if (i < 256)
            Serial.write(' ');
        Serial.print(index, HEX);
        Serial.write('.');
        Serial.print(s);
    }
    Serial.print(F("   +------------------------------------------------+ +----------------+\r\n"));
}


void handler(void *data) 
{

  // Serial.println("The wdt is being feed");
  // Serial.flush(); 
  api.system.wdt.reset();
}

void setup() {
  // put your setup code here, to run once:
    Serial.begin(115200,RAK_CUSTOM_MODE);
    Serial.setTimeout(6000);
    Serial1.begin(9600);
    Serial1.setTimeout(6000);
    Serial.println("LoRa P2P mesh Gateway node");
    Serial.println("------------------------------------------------------");
    delay(2000);
    
    if(api.lora.nwm.get() != 0)
    {
        Serial.printf("Set Node device work mode %s\r\n",
        api.lora.nwm.set() ? "Success" : "Fail");
        api.system.reboot();
    }

    Serial.println("P2P Start");
    Serial.printf("Hardware ID: %s\r\n", api.system.chipId.get().c_str());
    Serial.printf("Model ID: %s\r\n", api.system.modelId.get().c_str());
    Serial.printf("RUI API Version: %s\r\n",api.system.apiVersion.get().c_str());
    Serial.printf("Firmware Version: %s\r\n",api.system.firmwareVersion.get().c_str());
    Serial.printf("AT Command Version: %s\r\n",api.system.cliVersion.get().c_str());  
    Serial.printf("Set P2P mode frequency %3.3f: %s\r\n", (myFreq / 1e6),
    api.lora.pfreq.set(myFreq) ? "Success" : "Fail"); 
    Serial.printf("Set P2P mode spreading factor %d: %s\r\n", sf,
    api.lora.psf.set(sf) ? "Success" : "Fail");

        Serial.printf("Set P2P mode bandwidth %d: %s\r\n", bw,
  		api.lora.pbw.set(bw) ? "Success" : "Fail");
    Serial.printf("Set P2P mode code rate 4/%d: %s\r\n", (cr + 5),
  		api.lora.pcr.set(cr) ? "Success" : "Fail");
    Serial.printf("Set P2P mode preamble length %d: %s\r\n", preamble,
  		api.lora.ppl.set(preamble) ? "Success" : "Fail");
    Serial.printf("Set P2P mode tx power %d: %s\r\n", txPower,
  		api.lora.ptp.set(txPower) ? "Success" : "Fail");
    api.lora.registerPRecvCallback(recv_cb);
    api.lora.registerPSendCallback(send_cb);

    // Register the CAD callback function
    api.lora.registerPSendCADCallback(cad_cb);
    Serial.printf("P2P set Rx mode %s\r\n",
  	api.lora.precv(65533) ? "Success" : "Fail");  

    if (api.system.timer.create(RAK_TIMER_0, (RAK_TIMER_HANDLER)handler, RAK_TIMER_PERIODIC) != true) 
    {
      Serial.printf("Creating timer failed.\r\n");
    } 
    else if (api.system.timer.start(RAK_TIMER_0, 7000, NULL) != true) 
    {
      Serial.printf("Starting timer failed.\r\n");
    }
    api.system.wdt.enable(wd_timer);
    Serial.flush();
    pinMode(RELAY,OUTPUT);
    digitalWrite(RELAY, LOW);  
    uint8_t prev_cmd=0;
    api.system.flash.get(CMD_LOC, (uint8_t *)&prev_cmd, sizeof(prev_cmd));
    if(prev_cmd==1)
    {
      digitalWrite(RELAY, HIGH); 
    }
}

void loop() 
{
  // put your main code here, to run repeatedly:
  if(rx_done == true)
  {
    // Serial.println("Data recived plan furture");
    Process_payload();
    rx_done = false;
  }
}
