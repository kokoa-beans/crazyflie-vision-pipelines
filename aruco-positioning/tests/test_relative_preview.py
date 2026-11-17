import unittest
import math

from webcam_bench.relative_preview import RelativePreview


def quality(p=(0.,0.,1.),eligible=True):
    return dict(position_eligible=eligible,translation_m=list(p) if p is not None else None)


class RelativePreviewTests(unittest.TestCase):
    def test_origin_from_first_eligible_only_and_zero_at_origin(self):
        preview=RelativePreview()
        a=preview.update(quality(eligible=False),1,1.05)
        self.assertIsNone(a['origin_camera_m'])
        b=preview.update(quality((2,3,4)),1.1,1.15)
        self.assertEqual(b['status'],'hold')
        self.assertEqual(b['relative_camera_m'],[0,0,0])
        self.assertEqual(b['proposed_camera_velocity_m_s'],[0,0,0])

    def test_direction_returns_towards_origin_and_vector_speed_is_capped(self):
        preview=RelativePreview();preview.update(quality(),1,1.05)
        result=preview.update(quality((1,-1,2)),1.1,1.15)
        velocity=result['proposed_camera_velocity_m_s']
        self.assertLess(velocity[0],0);self.assertGreater(velocity[1],0);self.assertLess(velocity[2],0)
        self.assertAlmostEqual(math.sqrt(sum(v*v for v in velocity)),.1)
        self.assertFalse(result['send_allowed']);self.assertFalse(result['valid_for_control'])

    def test_rejection_clears_previous_proposal(self):
        preview=RelativePreview();preview.update(quality(),1,1.05)
        preview.update(quality((.1,0,1)),1.1,1.15)
        result=preview.update(quality(None,False),1.2,1.25)
        self.assertEqual(result['status'],'blocked')
        self.assertEqual(result['proposed_camera_velocity_m_s'],[0,0,0])
        self.assertEqual(result['origin_camera_m'],[0,0,1])

    def test_stale_future_and_nonincreasing_times_block(self):
        for received,evaluation,reason in [(1.1,1.4,'invalid_or_stale_host_age'),
                                          (1.1,1.,'invalid_or_stale_host_age'),
                                          (1.,1.05,'nonincreasing_receipt_time'),
                                          (float('nan'),1.1,'invalid_timestamp')]:
            preview=RelativePreview();preview.update(quality(),1,1.05)
            result=preview.update(quality((1,0,1)),received,evaluation)
            self.assertEqual(result['reason'],reason)
            self.assertEqual(result['proposed_camera_velocity_m_s'],[0,0,0])

    def test_receipt_gap_blocks_current_sample_and_origin_is_not_reanchored(self):
        preview=RelativePreview();preview.update(quality(),1,1.05)
        result=preview.update(quality((1,0,1)),2,2.05)
        self.assertEqual(result['reason'],'receipt_gap')
        result=preview.update(quality((1,0,1)),2.1,2.15)
        self.assertEqual(result['origin_camera_m'],[0,0,1])
        self.assertEqual(result['status'],'propose_return')

    def test_bad_coordinates_never_produce_proposals(self):
        for p in (None,[1,2],[0,float('nan'),1],[0,float('inf'),1]):
            preview=RelativePreview()
            result=preview.update({'position_eligible':True,'translation_m':p},1,1.05)
            self.assertEqual(result['reason'],'invalid_XYZ')
            self.assertIsNone(preview.origin)

    def test_invalid_parameters_rejected(self):
        for value in (0,-1,float('nan')):
            with self.assertRaises(ValueError):RelativePreview(max_speed=value)


if __name__=='__main__':unittest.main()
