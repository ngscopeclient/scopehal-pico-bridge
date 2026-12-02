/***********************************************************************************************************************
*                                                                                                                      *
* ps6000d                                                                                                              *
*                                                                                                                      *
* Copyright (c) 2012-2026 Andrew D. Zonenberg and contributors                                                         *
* All rights reserved.                                                                                                 *
*                                                                                                                      *
* Redistribution and use in source and binary forms, with or without modification, are permitted provided that the     *
* following conditions are met:                                                                                        *
*                                                                                                                      *
*    * Redistributions of source code must retain the above copyright notice, this list of conditions, and the         *
*      following disclaimer.                                                                                           *
*                                                                                                                      *
*    * Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the       *
*      following disclaimer in the documentation and/or other materials provided with the distribution.                *
*                                                                                                                      *
*    * Neither the name of the author nor the names of any contributors may be used to endorse or promote products     *
*      derived from this software without specific prior written permission.                                           *
*                                                                                                                      *
* THIS SOFTWARE IS PROVIDED BY THE AUTHORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED   *
* TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL *
* THE AUTHORS BE HELD LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES        *
* (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR       *
* BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT *
* (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE       *
* POSSIBILITY OF SUCH DAMAGE.                                                                                          *
*                                                                                                                      *
***********************************************************************************************************************/

/**
	@file
	@author Andrew D. Zonenberg
	@brief Waveform data thread (data plane traffic only, no control plane SCPI)
 */
#include "ps6000d.h"
#include <string.h>
#include "../xptools/TimeUtil.h"

using namespace std;

volatile bool g_waveformThreadQuit = false;
float InterpolateTriggerTime(int16_t* buf);

vector<PICO_CHANNEL> g_channelIDs;

uint32_t g_lastTxSeq = 0;
uint32_t g_lastRxAck = 0;

void CheckForACKs(Socket& client);

void CheckForACKs(Socket& client)
{
	while(client.GetRxBytesAvailable() >= 4)
	{
		if(!client.RecvLooped((uint8_t*)&g_lastRxAck, sizeof(g_lastRxAck)))
			break;
		LogTrace("Got ACK %u\n", g_lastRxAck);
	}
}

void WaveformServerThread()
{
#ifdef __linux__
	pthread_setname_np(pthread_self(), "WaveformThread");
#endif

	g_lastTxSeq = 0;
	g_lastRxAck = 0;

	Socket client = g_dataSocket.Accept();
	LogVerbose("Client connected to data plane socket\n");

	if(!client.IsValid())
		return;
	if(!client.DisableNagle())
		LogWarning("Failed to disable Nagle on socket, performance may be poor\n");

	//Set up channel IDs
	g_channelIDs.clear();
	for(size_t i=0; i<g_numChannels; i++)
		g_channelIDs.push_back((PICO_CHANNEL)i);
	for(size_t i=0; i<g_numDigitalPods; i++)
		g_channelIDs.push_back((PICO_CHANNEL)(PICO_PORT0 + i));

	map<size_t, int16_t*> waveformBuffers;
	uint64_t numSamples = 0;
	uint32_t numSamples_int = 0;
	uint16_t numchans;
	while(!g_waveformThreadQuit)
	{
		int16_t ready;
		{
			lock_guard<mutex> lock(g_mutex);
			switch(g_pico_type)
			{
				case PICO2000A:
					ps2000aIsReady(g_hScope, &ready);
					break;
				case PICO3000A:
					ps3000aIsReady(g_hScope, &ready);
					break;
				case PICO4000A:
					ps4000aIsReady(g_hScope, &ready);
					break;
				case PICO5000A:
					ps5000aIsReady(g_hScope, &ready);
					break;
				case PICO6000A:
					ps6000aIsReady(g_hScope, &ready);
					break;
				case PICOPSOSPA:
					psospaIsReady(g_hScope, &ready);
					break;
			}
		}

		if( (ready == 0) || (!g_triggerArmed) )
		{
			std::this_thread::sleep_for(std::chrono::microseconds(1000));
			continue;
		}

		double t1 = GetTime();
		double t2;
		double t3;

		size_t interval;
		map<size_t, bool> channelOn;
		bool msoPodEnabled[2];
		{
			lock_guard<mutex> lock(g_mutex);

			interval = g_sampleIntervalDuringArm;
			channelOn = g_channelOnDuringArm;
			msoPodEnabled[0] = g_msoPodEnabledDuringArm[0];
			msoPodEnabled[1] = g_msoPodEnabledDuringArm[1];

			//Stop the trigger
			PICO_STATUS status = PICO_OPERATION_FAILED;
			switch(g_pico_type)
			{
				case PICO2000A:
					status = ps2000aStop(g_hScope);
					break;
				case PICO3000A:
					status = ps3000aStop(g_hScope);
					break;
				case PICO4000A:
					status = ps4000aStop(g_hScope);
					break;
				case PICO5000A:
					status = ps5000aStop(g_hScope);
					break;
				case PICO6000A:
					status = ps6000aStop(g_hScope);
					break;
				case PICOPSOSPA:
					status = psospaStop(g_hScope);
					break;
			}
			if(PICO_OK != status)
				LogFatal("psXXXXStop failed (code 0x%x)\n", status);

			t2 = GetTime();
			//LogDebug("delta 2 1 %.3f ms\n", (t2 - t1) * 1000);

			//Verify it's actually stopped

			//Set up buffers if needed
			if(g_memDepthChanged || waveformBuffers.empty())
			{
				//LogVerbose("Reallocating buffers\n");

				//Clear out old buffers
				for(auto ch : g_channelIDs)
				{
					switch(g_pico_type)
					{
						case PICO2000A:
							ps2000aSetDataBuffer(g_hScope, (PS2000A_CHANNEL)ch, NULL,
												0, 0, PS2000A_RATIO_MODE_NONE);
							break;
						case PICO3000A:
							ps3000aSetDataBuffer(g_hScope, (PS3000A_CHANNEL)ch, NULL,
												0, 0, PS3000A_RATIO_MODE_NONE);
							break;
						case PICO4000A:
							ps4000aSetDataBuffer(g_hScope, (PS4000A_CHANNEL)ch, NULL,
												0, 0, PS4000A_RATIO_MODE_NONE);
							break;
						case PICO5000A:
							ps5000aSetDataBuffer(g_hScope, (PS5000A_CHANNEL)ch, NULL,
												0, 0, PS5000A_RATIO_MODE_NONE);
							break;
						case PICO6000A:
							ps6000aSetDataBuffer(g_hScope, ch, NULL,
												0, PICO_INT16_T, 0, PICO_RATIO_MODE_RAW, PICO_CLEAR_ALL);
							break;
						case PICOPSOSPA:
							psospaSetDataBuffer(g_hScope, ch, NULL,
												0, PICO_INT16_T, 0, PICO_RATIO_MODE_RAW, PICO_CLEAR_ALL);
							break;
					}
				}

				//Clear out old buffers
				for(size_t i=0; i<g_channelIDs.size(); i++)
				{
					if(waveformBuffers[i])
					{
						delete[] waveformBuffers[i];
						waveformBuffers[i] = NULL;
					}
				}

				//Set up new ones
				//TODO: Only allocate memory if the channel is actually enabled
				for(size_t i=0; i<g_channelIDs.size(); i++)
				{
					//Allocate memory if needed
					waveformBuffers[i] = new int16_t[g_captureMemDepth];
					memset(waveformBuffers[i], 0x00, g_captureMemDepth * sizeof(int16_t));

					//Give it to the scope, removing any other buffer we might have
					auto ch = g_channelIDs[i];
					switch(g_pico_type)
					{
						case PICO2000A:
							status = ps2000aSetDataBuffer(g_hScope, (PS2000A_CHANNEL)ch, waveformBuffers[i],
														g_captureMemDepth, 0, PS2000A_RATIO_MODE_NONE);
							break;
						case PICO3000A:
							status = ps3000aSetDataBuffer(g_hScope, (PS3000A_CHANNEL)ch, waveformBuffers[i],
														g_captureMemDepth, 0, PS3000A_RATIO_MODE_NONE);
							break;
						case PICO4000A:
							status = ps4000aSetDataBuffer(g_hScope, (PS4000A_CHANNEL)ch, waveformBuffers[i],
														g_captureMemDepth, 0, PS4000A_RATIO_MODE_NONE);
							break;
						case PICO5000A:
							status = ps5000aSetDataBuffer(g_hScope, (PS5000A_CHANNEL)ch, waveformBuffers[i],
														g_captureMemDepth, 0, PS5000A_RATIO_MODE_NONE);
							break;
						case PICO6000A:
							status = ps6000aSetDataBuffer(g_hScope, (PICO_CHANNEL)ch, waveformBuffers[i],
														g_captureMemDepth, PICO_INT16_T, 0, PICO_RATIO_MODE_RAW, PICO_ADD);
							break;
						case PICOPSOSPA:
							status = psospaSetDataBuffer(g_hScope, (PICO_CHANNEL)ch, waveformBuffers[i],
														g_captureMemDepth, PICO_INT16_T, 0, PICO_RATIO_MODE_RAW, PICO_ADD);
							break;
					}
					if(status != PICO_OK)
						LogFatal("psXXXXSetDataBuffer for channel %d failed (code 0x%x)\n", ch, status);
				}

				g_memDepthChanged = false;
			}

			t3 = GetTime();
			//LogDebug("delta 3 2 %.3f ms\n", (t3 - t2) * 1000);

			//Download the data from the scope
			numSamples = g_captureMemDepth;
			numSamples_int = g_captureMemDepth;
			int16_t overflow = 0;
			switch(g_pico_type)
			{
				case PICO2000A:
					status = ps2000aGetValues(g_hScope, 0, &numSamples_int, 1, PS2000A_RATIO_MODE_NONE, 0, &overflow);
					numSamples = numSamples_int;
					break;
				case PICO3000A:
					status = ps3000aGetValues(g_hScope, 0, &numSamples_int, 1, PS3000A_RATIO_MODE_NONE, 0, &overflow);
					numSamples = numSamples_int;
					break;
				case PICO4000A:
					status = ps4000aGetValues(g_hScope, 0, &numSamples_int, 1, PS4000A_RATIO_MODE_NONE, 0, &overflow);
					numSamples = numSamples_int;
					break;
				case PICO5000A:
					status = ps5000aGetValues(g_hScope, 0, &numSamples_int, 1, PS5000A_RATIO_MODE_NONE, 0, &overflow);
					numSamples = numSamples_int;
					break;
				case PICO6000A:
					status = ps6000aGetValues(g_hScope, 0, &numSamples, 1, PICO_RATIO_MODE_RAW, 0, &overflow);
					break;
				case PICOPSOSPA:
					status = psospaGetValues(g_hScope, 0, &numSamples, 1, PICO_RATIO_MODE_RAW, 0, &overflow);
					break;
			}
			if(status == PICO_NO_SAMPLES_AVAILABLE)
			{
				LogVerbose("PICO_NO_SAMPLES_AVAILABLE\n");
				//This response will occur if some setting like vertical scale changed just before aGetValues.
				//flush buffers and update channel
				g_memDepthChanged = true;
				UpdateTrigger(true);
				continue;
			}
			if(PICO_OK != status)
				LogFatal("psXXXXGetValues (code 0x%x)\n", status);

			//Figure out how many channels are active in this capture
			numchans = 0;
			for(size_t i=0; i<g_numChannels; i++)
			{
				if(g_channelOnDuringArm[i])
					numchans ++;
			}
			for(size_t i=0; i<g_numDigitalPods; i++)
			{
				if(g_msoPodEnabledDuringArm[i])
					numchans ++;
			}
		}

		double t4 = GetTime();
		LogDebug("delta 4 3 GetValues %.3f ms\n", (t4 - t3) * 1000);

		//Do *not* hold mutex while sending data to the client
		//This can take a long time and we don't want to block the control channel
		{
			//Bump sequence number
			g_lastTxSeq ++;

			#pragma pack(push, 1)
			struct
			{
				//Sequence number
				uint32_t sequence;

				//Number of channels in the current waveform
				uint16_t numChannels;

				//Sample interval.
				//May be different from m_srate if we changed the rate after the trigger was armed
				int64_t fs_per_sample;
			} wfmhdrs;
			#pragma pack(pop)
			wfmhdrs.sequence = g_lastTxSeq;
			wfmhdrs.numChannels = numchans;
			wfmhdrs.fs_per_sample = interval;

			//Send the top level waveform headers
			//TODO: send overflow flags to client
			if(!client.SendLooped((uint8_t*)&wfmhdrs, sizeof(wfmhdrs)))
				break;

			//Process incoming ACKs
			CheckForACKs(client);

			//Backpressure if we have too many waveforms in flight
			const int maxWaveformsInFlight = 5;
			while( (g_lastTxSeq - g_lastRxAck) >= maxWaveformsInFlight)
				CheckForACKs(client);

			//Interpolate trigger position if we're using an analog level trigger
			bool triggerIsAnalog = (g_triggerChannel < g_numChannels);
			float trigphase = 0;
			if(triggerIsAnalog)
				trigphase = InterpolateTriggerTime(waveformBuffers[g_triggerChannel]);

			//Send data for each channel to the client
			for(size_t i=0; i<g_channelIDs.size(); i++)
			{
				//Analog channels
				if((i < g_numChannels) && (channelOn[i]) )
				{
					#pragma pack(push, 1)
					struct
					{
						size_t nchan;
						size_t numSamples;
						float scale;
						float offset;
						float trigphase;
					} chdrs;
					#pragma pack(pop)

					chdrs.nchan = i;
					chdrs.numSamples = numSamples;
					chdrs.scale = g_roundedRange[i] / g_scaleValue;
					chdrs.offset = g_offsetDuringArm[i];
					chdrs.trigphase = trigphase;

					//Send channel headers
					if(!client.SendLooped((uint8_t*)&chdrs, sizeof(chdrs)))
						break;

					//Send the actual waveform data
					if(!client.SendLooped((uint8_t*)waveformBuffers[i], numSamples * sizeof(int16_t)))
						break;
				}

				//Digital channels
				else if( (i >= g_numChannels) && (msoPodEnabled[i - g_numChannels]) )
				{
					#pragma pack(push, 1)
					struct
					{
						size_t nchan;
						size_t numSamples;
						float trigphase;
					} chdrs;
					#pragma pack(pop)
					chdrs.nchan = i;
					chdrs.numSamples = numSamples;
					chdrs.trigphase = trigphase;

					if(!client.SendLooped((uint8_t*)&chdrs, sizeof(chdrs)))
						break;
					if(!client.SendLooped((uint8_t*)waveformBuffers[i], numSamples * sizeof(int16_t)))
						break;
				}
			}
		}

		double t5 = GetTime();
		LogDebug("delta 5 4 socketpush %.3f ms\n", (t5 - t4) * 1000);

		//Need mutex here to update global state
		{
			lock_guard<mutex> lock(g_mutex);

			//Re-arm the trigger if doing repeating triggers
			if(g_triggerOneShot)
			{
				g_triggerArmed = false;
			}
			else
			{
				if(g_captureMemDepth != g_memDepth)
					g_memDepthChanged = true;

				//Restart
				StartCapture(false);
			}
		}
	}

	LogDebug("Client disconnected from data plane socket\n");
	{
		lock_guard<mutex> lock(g_mutex);
		Stop();
	}

	//Clean up temporary buffers
	for(auto it : waveformBuffers)
		delete[] it.second;
}

float InterpolateTriggerTime(int16_t* buf)
{
	if(g_triggerSampleIndex <= 0)
		return 0;

	//trigger scale value depends on ADC setting and is different for EXT trig input
	size_t trigmaxcount = g_scaleValue;
	if(g_triggerChannel == PICO_TRIGGER_AUX)
	{
		//set model dependent EXT trig scale value
		trigmaxcount = 32767;
		if(g_series == 6)
			trigmaxcount = 32512;
	}

	float trigscale = g_roundedRange[g_triggerChannel] / trigmaxcount;
	float trigoff = g_offsetDuringArm[g_triggerChannel];

	float fa = buf[g_triggerSampleIndex-1] * trigscale + trigoff;
	float fb = buf[g_triggerSampleIndex] * trigscale + trigoff;

	//no need to divide by time, sample spacing is normalized to 1 timebase unit
	float slope = (fb - fa);
	float delta = g_triggerVoltage - fa;
	if(slope == 0)
		return 0;
	else
		return delta / slope;
}
