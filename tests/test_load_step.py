"""Replay HLW8032 frames in the Debug ELF. Requires pyelftools and unicorn.

Run with python tests/test_load_step.py after building the Debug preset.
All writes target emulator RAM, never a physical board.
"""
from pathlib import Path
import binascii
import struct
import unittest

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_SP


class FirmwareTest(unittest.TestCase):
    def setUp(self):
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
        self.cpu.mem_map(0x08000000, 128 * 1024)
        self.cpu.mem_map(0x20000000, 32 * 1024)
        with (Path(__file__).resolve().parents[1] / 'build/Debug/OutletGuard.elf').open('rb') as fh:
            elf = ELFFile(fh)
            symbols = list(elf.get_section_by_name('.symtab').iter_symbols())
            self.addr = {s.name: s['st_value'] for s in symbols}
            self.size = {s.name: s['st_size'] for s in symbols}
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD' and segment['p_filesz']:
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
        # Stub peripheral access and event delivery. The protection logic runs unchanged.
        for name in ('HAL_GPIO_WritePin', 'OG_SaveSettings', 'OG_Event'):
            self.cpu.mem_write(self.addr[name] & ~1, bytes.fromhex('01 20 70 47'))  # return 1
        self.cpu.mem_write(self.addr['s_k2_on'], b'\x01')

    def call(self, name, *args):
        for reg, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1), args):
            self.cpu.reg_write(reg, value & 0xffffffff)
        self.cpu.reg_write(UC_ARM_REG_SP, 0x20008000)
        self.cpu.reg_write(UC_ARM_REG_LR, 0x0801f001)
        self.cpu.emu_start(self.addr[name] | 1, 0x0801f000, count=200000)
        self.assertEqual(self.cpu.reg_read(UC_ARM_REG_PC), 0x0801f000)
        return self.cpu.reg_read(UC_ARM_REG_R0)

    def read(self, name):
        return bytes(self.cpu.mem_read(self.addr[name], self.size[name]))

    def frame(self, ms, loaded=False, update=False, state=0x55, flags=None, sample=None):
        # Captured R002 sample. I_REG selects 17 or 522 mA, P_REG selects 0.6 or 110 W.
        raw = bytearray.fromhex('55 5a 02 d9 b0 00 05 ec 00 3c fa 06 ed c4 4f 77 c0 6f a4 eb 61 00 20 6e')
        raw[0] = state
        if loaded:
            raw[11:14] = (14950).to_bytes(3, 'big')
            raw[17:20] = (44500).to_bytes(3, 'big')
        if sample:
            v, i, p = sample
            raw[2:20] = b''.join(n.to_bytes(3, 'big') for n in (v, 188, i, 500, p * 5, 47))
        raw[20] = flags if flags is not None else (0x71 if update else 0x61)
        raw[23] = sum(raw[2:23]) & 255
        self.cpu.mem_write(self.addr['uwTick'], struct.pack('<I', ms & 0xffffffff))
        self.cpu.mem_write(0x20006000, bytes(raw))
        self.call('Parse_Frame', 0x20006000)
        self.call('HLW8032_GetData', self.addr['s_hlw'])
        self.call('OG_ProtectionTick', ms)

    def telemetry(self):
        self.call('OG_SendTelemetry', 0xffff)
        index = (self.read('s_tx_head')[0] - 1) % 12
        return self.read('s_tx_queue')[index * 256:(index + 1) * 256].split(b'*')[0]


class LoadStepTest(FirmwareTest):
    def light(self, end=5000):
        self.frame(end - 5000, update=True)
        for t in range(end - 4500, end, 500):
            self.frame(t)
        self.assertEqual(self.read('s_k2_on'), b'\x01')

    def assert_trip(self, code=1):
        self.assertEqual(self.read('s_k2_on'), b'\x00')
        self.assertEqual(int.from_bytes(self.read('s_latched_fault_code'), 'little'), code)

    def test_new_power_completes_transition(self):
        self.light()
        self.frame(5000, loaded=True)
        self.assertIn(b'VALID=0,METER_OK=1', self.telemetry())
        self.assertIn(b'METER_ERR=P_WAIT', self.telemetry())
        self.assertIn(b'I_MA=522,P_X10=6,', self.telemetry())
        self.assertIn(b'P_AGE_MS=5000,', self.telemetry())
        self.assertFalse(self.call('OG_MeterReady', self.addr['s_hlw'], 5000))
        self.frame(5400, loaded=True, update=True)
        self.assertIn(b'VALID=1,METER_OK=1', self.telemetry())
        self.assertIn(b'P_AGE_MS=0,', self.telemetry())
        self.assertEqual(self.read('s_k2_on'), b'\x01')
        for t in range(6400, 10401, 1000):
            self.frame(t, loaded=True)
            self.assertIn(b'VALID=1,METER_OK=1', self.telemetry())
        self.frame(10401, loaded=True)
        self.assert_trip()

    def test_k2_off_defers_power_then_expires_without_latching(self):
        self.frame(100, loaded=True, update=True)
        self.cpu.mem_write(self.addr['s_k2_on'], b'\x00')
        for t in range(200, 5201, 1000):
            self.frame(t)
            self.assertIn(b'METER_ERR=P_WAIT', self.telemetry())
            self.assertFalse(self.call('OG_MeterReady', self.addr['s_hlw'], t))
        self.frame(5201)
        self.assertIn(b'METER_ERR=P_STALE', self.telemetry())
        self.assertFalse(self.call('OG_MeterReady', self.addr['s_hlw'], 5201))
        self.assertEqual(self.read('s_fault_latched'), b'\x00')
        self.frame(5300, update=True)
        self.assertIn(b'VALID=1,METER_OK=1', self.telemetry())
        self.assertEqual(self.read('s_k2_on'), b'\x00')

    def test_falling_load_recovers_within_five_seconds(self):
        self.frame(100, loaded=True, update=True)
        for t in range(200, 5200, 1000):
            self.frame(t)
            self.assertIn(b'METER_ERR=P_WAIT', self.telemetry())
        self.frame(5199, update=True)
        self.assertIn(b'VALID=1,METER_OK=1', self.telemetry())
        self.assertIn(b'I_MA=17,P_X10=6,', self.telemetry())
        self.assertEqual(self.read('s_k2_on'), b'\x01')

    def test_drop_cannot_revive_expired_low_power_sample(self):
        self.frame(0, loaded=True, update=True)
        for t in range(1000, 5001, 1000):
            self.frame(t, loaded=True)
        self.frame(5001)
        self.assertIn(b'METER_ERR=P_STALE', self.telemetry())
        self.assert_trip()

    def test_chatter_cannot_extend_deadline_even_across_tick_wrap(self):
        start = 0xffffff00
        self.light(start)
        for dt in range(0, 5001, 500):
            self.frame(start + dt, loaded=dt % 1000 == 0)
            self.assertEqual(self.read('s_k2_on'), b'\x01')
        self.frame(start + 5001, loaded=True)
        self.assert_trip()
        self.frame(start + 5100, loaded=True, update=True)
        self.assert_trip()

    def test_missing_link_does_not_get_a_grace_period(self):
        self.light()
        self.frame(6100, loaded=True)
        self.assert_trip()

    def test_bad_frames_abort_transition(self):
        for invalid in (dict(state=0xaa), dict(state=0xf2), dict(flags=0x41), dict(flags=0x21)):
            with self.subTest(invalid=invalid):
                self.setUp()
                self.light()
                self.frame(5000, loaded=True)
                self.frame(5100, loaded=True, **invalid)
                self.assert_trip()

    def test_suspected_and_confirmed_overload_still_trip(self):
        # OG_Config.power_trip_w is at offset 10. 522 mA is about 121 VA.
        for fresh in (False, True):
            with self.subTest(fresh=fresh):
                self.setUp()
                self.cpu.mem_write(self.addr['s_config'] + 10, struct.pack('<H', 100))
                self.light()
                self.frame(5000, loaded=True, update=fresh)
                self.assert_trip(10 if fresh else 1)


class ResistanceTripTest(FirmwareTest):
    def legacy_settings(self, fault=0):
        data = struct.pack('<III8HBBH', 0x31474643, 8, 590, 0, 180, 0, 0, 650, 800,
                           250, 800, 127, 0, (0x8000 | fault) if fault else 0)
        data += struct.pack('<HHI', binascii.crc_hqx(data, 65535), 0xa55a, 0xffffffff)
        self.cpu.mem_write(self.addr['__og_settings_start__'], data)
        self.call('OG_LoadSettings')
        self.cpu.mem_write(self.addr['HAL_GPIO_ReadPin'] & ~1, bytes.fromhex('00 20 70 47'))

    def result(self, mohm, valid=True):
        self.cpu.mem_write(self.addr['s_measure'] + 116, struct.pack('<I', mohm))
        self.cpu.mem_write(self.addr['s_measure'] + 124, bytes([valid]))

    def test_legacy_limit_does_not_override_10_ohm_trip(self):
        self.legacy_settings()
        self.call('OG_SendConfig', 1)
        self.assertIn(b'BASE_R_MOHM=590,R_TRIP_MOHM=10000,DELTA_TRIP_MOHM=10000', self.read('s_tx_queue'))
        for value in (5111, 9999):
            self.result(value)
            self.frame(100, update=True)
            self.assertEqual(self.read('s_k2_on'), b'\x01')
        self.call('OG_SendStatus', 2)
        self.assertIn(b'HEALTH=WARNING', self.read('s_tx_queue'))
        self.result(10000)
        self.frame(200, update=True)
        self.assertEqual(self.read('s_k2_on'), b'\x00')
        self.assertEqual(int.from_bytes(self.read('s_latched_fault_code'), 'little'), 12)

    def test_increment_condition_independent_of_total_limit(self):
        self.legacy_settings()
        # Lower only the delta threshold in emulated RAM to isolate its comparison.
        self.cpu.mem_write(self.addr['s_config'] + 22, struct.pack('<H', 2000))
        self.result(2589)
        self.assertFalse(self.call('OG_ResistanceTrip'))
        self.result(2590)
        self.assertTrue(self.call('OG_ResistanceTrip'))

    def test_existing_lock_needs_new_valid_recheck_strictly_below_limit(self):
        self.cpu.mem_write(self.addr['s_k2_on'], b'\x00')
        self.legacy_settings(12)
        for t in (1200, 1300, 1400):
            self.frame(t, update=True)
            self.call('OG_BootTick', t)
        self.assertEqual(self.read('s_k2_on'), b'\x00')
        self.assertEqual(self.read('s_fault_latched'), b'\x01')
        self.result(5111)
        self.call('OG_ClearFault', 1)
        self.assertEqual(self.read('s_fault_latched'), b'\x01')
        self.cpu.mem_write(self.addr['s_valid_measure_seq'], struct.pack('<I', 1))
        for value, valid in ((10590, True), (10000, True), (0, False)):
            self.result(value, valid)
            self.call('OG_ClearFault', 2)
            self.assertEqual(self.read('s_fault_latched'), b'\x01')
        self.result(9999)
        self.call('OG_ClearFault', 3)
        self.assertEqual(self.read('s_fault_latched'), b'\x00')
        self.assertEqual(self.read('s_k2_on'), b'\x00')
        self.result(10000)
        self.cpu.mem_write(0x20006100, b'K2=1\0')
        self.call('OG_SetOutput', 4, 0x20006100)
        self.assertEqual(self.read('s_k2_on'), b'\x00')
        self.assertIn(b'CODE=SAFETY_INTERLOCK', self.read('s_tx_queue'))


class ImpedanceTest(FirmwareTest):
    def begin(self, ms=0, loaded=False):
        self.cpu.mem_write(self.addr['s_k2_on'], bytes([loaded]))
        self.cpu.mem_write(self.addr['s_boot_state'], b'\x02')
        self.frame(ms, loaded=loaded, update=True)
        self.call('OG_StartMeasure', 1)
        self.assertIn(b'PRE_MS=5000' if loaded else b'PRE_MS=20000', self.read('s_tx_queue'))

    def step(self, t, sample=None, update=False):
        self.frame(t, sample=sample, update=update)
        self.call('OG_MeasureTick', t)

    def start_pulse(self, start):
        self.begin(start - 500)
        for dt in range(-400, 1, 100):
            self.step(start + dt, (23149, 17, 6), update=True)
        self.assertEqual(self.read('s_k1_on'), b'\x01')

    def test_two_second_settle_excludes_early_and_partial_frames(self):
        start = 0xfffffc00
        self.start_pulse(start)
        for dt in (100, 1200, 1500, 1800, 1999):
            self.step(start + dt, (23241, 138, 798), update=True)
        self.assertEqual(self.read('s_measure')[24:28], bytes(4))
        valid = (23034, 231, 538)
        self.step(start + 2000, valid, update=True)
        self.assertEqual(self.read('s_measure')[24:28], struct.pack('<I', 1))
        for dt, flags in ((2100, 0x61), (2200, 0x51)):
            self.frame(start + dt, sample=valid, flags=flags)
            self.call('OG_MeasureTick', start + dt)
            self.assertEqual(self.read('s_measure')[24:28], struct.pack('<I', 1))
        for dt in (2300, 2400, 2500):
            self.step(start + dt, valid, update=True)
            self.assertEqual(self.read('s_k1_on'), bytes([dt != 2500]))
        self.assertIn(b'RESULT=OK,R_MOHM=4992,', self.read('s_tx_queue'))

    def test_deadline_overrides_fourth_probe_sample(self):
        start = 1000
        self.start_pulse(start)
        for dt in (1000, 1999, 2000, 3200, 4999, 5000):
            if dt == 4999:
                self.step(start + 4100, (23034, 231, 538))
            self.step(start + dt, (23034, 231, 538), update=True)
            self.assertEqual(self.read('s_k1_on'), bytes([dt < 5000]))
        self.assertIn(b'MEASURE_STABILITY_TIMEOUT,N1=5,NP1=5,N2=3', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_valid_measure_seq'), bytes(4))

    def test_rising_voltage_clamps_to_valid_zero_at_first_stable_window(self):
        # Reproduce the observed 231.49 -> 231.95 V rise with the load connected.
        start = 0xfffff800
        self.begin(start - 500, loaded=True)
        for dt in range(-400, 1, 100):
            self.step(start + dt, (23149, 74, 161), update=True)
        high = (23195, 357, 830)
        for dt in range(100, 2400, 100):
            self.step(start + dt, high, update=True)
            self.assertEqual(self.read('s_k1_on'), bytes([dt < 2300]))
        for dt in range(2400, 5100, 100):
            self.step(start + dt, (23034, 357, 826), update=True)
        tx = self.read('s_tx_queue')
        self.assertEqual(tx.count(b'MEASURE_RESULT'), 1)
        self.assertIn(b'RESULT=OK,R_MOHM=0,BASE_R_MOHM=0,V1_X100=23149', tx)
        self.assertIn(b'V2_X100=23195,', tx)
        self.assertIn(b'METHOD=CLAMP_ZERO', tx)
        self.assertEqual(self.read('s_probe_last_off_ms'), struct.pack('<I', (start + 2300) & 0xffffffff))
        self.assertEqual(self.read('s_config')[16:20], bytes(4))
        self.assertEqual(self.read('s_valid_measure_seq'), struct.pack('<I', 1))
        self.assertEqual(self.read('s_k2_on'), b'\x01')
        self.cpu.mem_write(self.addr['HAL_GPIO_ReadPin'] & ~1, bytes.fromhex('00 20 70 47'))
        self.cpu.mem_write(self.addr['s_temp_valid'], b'\x01')
        self.call('OG_SendStatus', 2)
        self.assertIn(b'HEALTH=NORMAL', self.read('s_tx_queue'))

    def test_no_drop_recheck_allows_manual_clear_only_and_leaves_k2_off(self):
        start = 1000
        self.cpu.mem_write(self.addr['s_config'] + 16, struct.pack('<I', 590))
        self.cpu.mem_write(self.addr['s_measure'] + 116, struct.pack('<I', 11000))
        self.cpu.mem_write(self.addr['s_fault_latched'], b'\x01')
        self.cpu.mem_write(self.addr['s_latched_fault_code'], struct.pack('<H', 12))
        self.cpu.mem_write(self.addr['s_boot_frame_count'], struct.pack('<I', 3))
        self.start_pulse(start)
        for dt in range(100, 2400, 100):
            self.step(start + dt, (23195, 232, 538), update=True)
        self.assertIn(b'RESULT=OK,R_MOHM=0,BASE_R_MOHM=590', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_config')[16:20], struct.pack('<I', 590))
        self.assertEqual(self.read('s_valid_measure_seq'), struct.pack('<I', 1))
        self.assertFalse(self.call('OG_ResistanceTrip'))
        self.assertEqual(self.read('s_fault_latched'), b'\x01')
        self.assertEqual(self.read('s_k2_on'), b'\x00')
        self.call('OG_ClearFault', 2)
        self.assertEqual(self.read('s_fault_latched'), b'\x00')
        self.assertEqual(self.read('s_k2_on'), b'\x00')
        for dt in range(2400, 16000, 500):
            self.step(start + dt, update=True)
            self.assertEqual(self.read('s_k1_on'), b'\x00')

    def test_no_drop_still_rejects_bad_power_step(self):
        self.start_pulse(1000)
        for t in range(1100, 3400, 100):
            self.step(t, (23195, 232, 1087), update=True)
        self.assertIn(b'MEASURE_POWER_STEP_INVALID', self.read('s_tx_queue'))
        self.assertNotIn(b'RESULT=OK,R_MOHM=', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_valid_measure_seq'), bytes(4))
        self.assertEqual(self.read('s_k1_on'), b'\x00')

    def test_meter_loss_during_sample_collection_aborts_immediately(self):
        start = 1000
        self.start_pulse(start)
        for dt in range(100, 2300, 100):
            self.step(start + dt, (23195, 232, 538), update=True)
        self.assertEqual(self.read('s_k1_on'), b'\x01')
        self.call('OG_MeasureTick', start + 3701)
        self.assertEqual(self.read('s_k1_on'), b'\x00')
        self.assertIn(b'METER_LOST_DURING_MEASURE', self.read('s_tx_queue'))

    def test_wait_14s_then_one_new_power_and_five_vi(self):
        self.begin()
        for t in range(100, 14000, 100):
            self.step(t)
            self.assertEqual(self.read('s_k1_on'), b'\x00')
        for t in range(14000, 14500, 100):
            self.step(t, (23149, 17, 6), update=t == 14000)
            self.assertEqual(self.read('s_k1_on'), bytes([t == 14400]))
        for t in range(14500, 16800, 100):
            self.step(t, (23034, 231, 538), update=True)
        self.assertEqual(self.read('s_k1_on'), b'\x00')
        self.assertIn(b'RESULT=OK,R_MOHM=4992,', self.read('s_tx_queue'))
        self.assertIn(b'N1=5,N2=4,NP1=1,METHOD=RATIO', self.read('s_tx_queue'))
        self.call('OG_StartMeasure', 2)
        self.assertIn(b'CODE=PROBE_COOLDOWN', self.read('s_tx_queue'))

    def test_baseline_timeout_does_not_start_cooldown(self):
        self.begin()
        for t in range(1000, 20001, 1000):
            self.step(t)
        self.call('OG_MeasureTick', 20001)
        self.assertIn(b'BASELINE_TIMEOUT,N1=0,NP1=0,N2=0', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_probe_last_off_ms'), bytes(4))
        self.assertEqual(self.read('s_k1_on'), b'\x00')

    def test_shared_cooldown_expires_ten_seconds_after_k1_off(self):
        for manual in (False, True):
            with self.subTest(manual=manual):
                self.setUp()
                self.cpu.mem_write(self.addr['HAL_GPIO_ReadPin'] & ~1, bytes.fromhex('00 20 70 47'))
                self.cpu.mem_write(self.addr['s_boot_state'], b'\x02')
                self.cpu.mem_write(0x20006100, b'K1=1\0')
                self.cpu.mem_write(0x20006200, b'K1=0\0')
                off = 0xfffff000
                self.frame(off - 500, update=True)
                self.call('OG_SetOutput', 1, 0x20006100)
                self.assertEqual(self.read('s_k1_on'), b'\x01')
                for dt in (0, 9000):
                    self.frame(off + dt, update=True)
                    self.call('OG_SetOutput', 2, 0x20006200)
                    self.assertEqual(int.from_bytes(self.read('s_probe_last_off_ms'), 'little'), off)
                for dt in (9999, 10000):
                    self.frame(off + dt, update=True)
                    if manual:
                        self.call('OG_SetOutput', 3, 0x20006100)
                        self.assertEqual(self.read('s_k1_on'), bytes([dt == 10000]))
                    else:
                        self.call('OG_StartMeasure', 3)
                        self.assertEqual(self.read('s_measure')[0], int(dt == 10000))

    def test_light_current_change_discards_partial_window(self):
        self.begin()
        self.step(100, update=True)
        for t in range(200, 1000, 100):
            self.step(t, (23149, 32, 6))
        self.assertEqual(self.read('s_k1_on'), b'\x00')
        self.step(1000, (23149, 125, 6))
        self.assertIn(b'BASELINE_LOAD_CHANGED', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_probe_last_off_ms'), bytes(4))

    def test_recheck_power_before_pulse(self):
        self.begin()
        self.cpu.mem_write(self.addr['s_config'] + 10, struct.pack('<H', 50))
        for t in range(100, 600, 100):
            self.step(t, update=True)
        self.assertIn(b'PROBE_POWER_INTERLOCK', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_k1_on'), b'\x00')

    def test_cancel_before_pulse_and_reject_k2_on_while_waiting(self):
        self.begin()
        self.cpu.mem_write(self.addr['HAL_GPIO_ReadPin'] & ~1, bytes.fromhex('00 20 70 47'))
        self.cpu.mem_write(0x20006100, b'K2=1\0')
        self.call('OG_SetOutput', 2, 0x20006100)
        self.assertIn(b'CODE=SAFETY_INTERLOCK', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_k2_on'), b'\x00')
        self.step(100, update=True)
        self.cpu.mem_write(0x20006100, b'K1=0\0')
        self.call('OG_SetOutput', 3, 0x20006100)
        for t in range(200, 900, 100):
            self.step(t, update=True)
        self.assertIn(b'MEASURE_CANCELLED_K1_OFF', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_probe_last_off_ms'), bytes(4))
        self.assertEqual(self.read('s_k1_on'), b'\x00')

    def test_loaded_requires_five_new_powers_and_equal_voltage_returns_zero(self):
        self.begin(loaded=True)
        for t in range(100, 1200, 100):
            self.step(t, (23149, 120, 267), update=t in (100, 800, 900, 1000, 1100))
            self.assertEqual(self.read('s_k1_on'), bytes([t == 1100]))
        for t in range(1200, 3500, 100):
            self.step(t, (23149, 368, 846), update=True)
        self.assertIn(b'RESULT=OK,R_MOHM=0,BASE_R_MOHM=0,V1_X100=23149', self.read('s_tx_queue'))
        self.assertIn(b'V2_X100=23149,', self.read('s_tx_queue'))
        self.assertIn(b'METHOD=CLAMP_ZERO', self.read('s_tx_queue'))
        self.assertEqual(self.read('s_k1_on'), b'\x00')
        self.assertEqual(self.read('s_valid_measure_seq'), struct.pack('<I', 1))
        self.assertEqual(self.read('s_config')[16:20], bytes(4))

    def test_historical_idle_and_probe_means(self):
        # Historical snapshots only support checking the calculation, not frame timing.
        for pre, probe, p, expected in [(23214, 23111, 679, 4456), (23218, 22878, 665, 14861)]:
            with self.subTest(expected=expected):
                self.setUp()
                self.begin()
                for t in range(100, 600, 100):
                    self.step(t, (pre, 17, 9), update=True)
                for t in range(600, 2900, 100):
                    self.step(t, (probe, 288, p), update=True)
                self.assertIn(f'RESULT=OK,R_MOHM={expected},'.encode(), self.read('s_tx_queue'))


if __name__ == '__main__':
    unittest.main()
