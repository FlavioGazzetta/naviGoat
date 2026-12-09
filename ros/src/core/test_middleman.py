import unittest
from unittest import mock

import middleman
from middleman import Middleman, Mode, classify, qwen_interpreter

# (said, mode, target); mode None means no mode change
CASES = [
    ('stop', Mode.IDLE, ''),
    ('pete stop following me', Mode.IDLE, ''),
    ("don't follow me", Mode.IDLE, ''),
    ('follow this person', Mode.FOLLOW, ''),
    ('keep following him', Mode.FOLLOW, ''),
    ('pete follow Alice', Mode.FOLLOW, ''),
    ('follow me to the kitchen', Mode.LOCATION, 'kitchen'),
    ('take me to the bathroom', Mode.LOCATION, 'bathroom'),
    ('take me to the toilet', Mode.LOCATION, 'bathroom'),
    ('I need the bathroom', Mode.LOCATION, 'bathroom'),
    ('take me outside', Mode.LOCATION, 'exit'),
    ('I have to pee', Mode.LOCATION, 'bathroom'),
    ('take me to the chair', Mode.OBJECT, 'chair'),
    ('bring me to the sofa', Mode.OBJECT, 'couch'),
    ('gps take me to 12 Main Street', Mode.GPS, '12 main street'),
    ('Hey Pete, GPS take me to South Kensington tube station', Mode.GPS, 'south kensington tube station'),
    ('manual mode', Mode.MANUAL, ''),
    ('pete enter manual mode', Mode.MANUAL, ''),
    ('switch to manual control', Mode.MANUAL, ''),
    ('let me drive', Mode.MANUAL, ''),
    ('help', Mode.HELP, ''),
    ("I'm lost", Mode.HELP, ''),
    ("I'm not lost", None, ''),
    ('hmm the thing', None, ''),
]

# said to the robot but about what the camera sees: sent as it was said to perception, no mode
PERCEPTION = ["what's in front of me", 'what is around me', 'is the light on?', "I'd like a coffee"]


class ClassifyTest(unittest.TestCase):
    def test_cases(self):
        for text, mode, target in CASES:
            with self.subTest(text):
                decision = classify(text)
                self.assertEqual((decision.mode, decision.target), (mode, target))

    def test_every_decision_has_something_to_say_or_forward(self):
        for text, mode, _ in CASES:
            with self.subTest(text):
                decision = classify(text)
                self.assertTrue(decision.reply or decision.forward)

    def test_scene_requests_go_to_perception(self):
        for text in PERCEPTION:
            with self.subTest(text):
                decision = classify(text)
                self.assertIsNone(decision.mode)
                self.assertEqual(decision.forward, text.lower().replace('?', ''))

    def test_where_is_x_takes_you_to_x(self):
        for text, mode, target in (('where is the cup', Mode.OBJECT, 'cup'), ('where are the glasses', Mode.OBJECT, 'glasses'),
                                   ('where is the bathroom', Mode.LOCATION, 'bathroom'), ('I lost my phone', Mode.OBJECT, 'cell phone'),
                                   ('find my keys', Mode.OBJECT, 'keys'), ('help me find my keys', Mode.OBJECT, 'keys'),
                                   ('where is the bottle', Mode.OBJECT, 'bottle')):
            with self.subTest(text):
                decision = classify(text)
                self.assertEqual((decision.mode, decision.target), (mode, target))
                self.assertEqual(decision.reply, f'Going to the {target}.')
                self.assertFalse(decision.forward)

    def test_where_is_never_says_it_cannot_look_for_things(self):
        for text in ('where is the cup', 'where is the piano', 'is there a chair nearby', 'do you see my keys', 'where'):
            with self.subTest(text):
                self.assertNotIn("Can't look for", classify(text).reply)

    def test_where_is_an_unknown_thing_is_not_guessed(self):
        self.assertEqual(classify('where is the piano').reply, "I don't know where the piano is.")

    def test_where_is_never_reaches_qwen(self):
        with mock.patch.object(middleman.urllib.request, 'urlopen', side_effect=AssertionError('Qwen was asked')):
            self.assertEqual(classify('pete where is the cup', interpreter=qwen_interpreter()).target, 'cup')

    def test_remember_this_place_saves_it_under_the_name(self):
        for text, name in (('remember this place as the study', 'study'), ('pete remember this place as study', 'study'),
                           ('save this spot as my room', 'room'), ('remember here as the lab', 'lab'),
                           ('mark this place called the garden', 'garden')):
            with self.subTest(text):
                decision = classify(text)
                self.assertEqual((decision.mode, decision.save_place), (None, name))
                self.assertEqual(decision.reply, f'Remembering this place as {name}.')

    def test_remember_this_place_without_a_name_asks_for_one(self):
        decision = classify('pete remember this place')
        self.assertEqual(decision.save_place, '')
        self.assertIn('call this place', decision.reply)

    def test_remember_this_place_is_not_set_off_by_ordinary_requests(self):
        for text in ('take me to the store near here', 'where is the store here', 'save me from here'):
            with self.subTest(text):
                self.assertEqual(classify(text).save_place, '')
                self.assertNotIn('call this place', classify(text).reply)

    MAPS = ['lab', 'map_1', 'map_2', 'map_4', 'house', 'second_floor']

    def test_a_new_map_gets_the_first_free_number(self):
        for text in ('pete start a new map', 'hey pete start new map', 'open new map', 'pete open a new map please', 'can you make a new map', 'new map', 'switch to a new map'):
            with self.subTest(text):
                decision = classify(text, maps=self.MAPS)
                self.assertEqual((decision.mode, decision.use_map, decision.reply), (None, 'map_3', 'Starting a new map.'))
        self.assertEqual(classify('start a new map', maps=['lab']).use_map, 'map_1')

    def test_a_new_map_can_be_named(self):
        for text, name in (('start a new map called office', 'office'), ('pete start new map called the office', 'office'), ('make a new map named office please', 'office'),
                           ('start a map called office', 'office'), ('start a new map called third floor', 'third_floor'), ('start a new map called the office map', 'office')):
            with self.subTest(text):
                self.assertEqual(classify(text, maps=self.MAPS).use_map, name)
        taken = classify('start a new map called house', maps=self.MAPS)
        self.assertEqual(taken.use_map, '')
        self.assertIn('already have a map called house', taken.reply)

    def test_switch_to_a_map(self):
        for text, name in (('switch to the house map', 'house'), ('hey pete switch to house map please', 'house'), ('open the house map', 'house'), ('use the lab map', 'lab'),
                           ('load the map called house', 'house'), ('go back to the lab map', 'lab'), ('switch back to the lab map', 'lab'), ('switch to map 2', 'map_2'),
                           ('switch to map two', 'map_2'), ('switch to map one', 'map_1'), ('go back to map number four', 'map_4'), ('switch to map house', 'house'),
                           ('change to the second floor map', 'second_floor'), ('open the second floor map again', 'second_floor'), ('switch to the second flor map', 'second_floor')):
            with self.subTest(text):
                decision = classify(text, maps=self.MAPS)
                self.assertEqual((decision.mode, decision.use_map), (None, name))
        for text, said in (('switch to the garden map', 'garden'), ('switch to map 3', 'map 3'), ('open map nine', 'map 9')):
            with self.subTest(text):
                decision = classify(text, maps=self.MAPS)
                self.assertEqual((decision.use_map, decision.reply), ('', f"I don't have a map called {said}."))
        self.assertEqual(classify('switch to the map', maps=self.MAPS).reply, 'Which map?')

    def test_maps_are_not_set_off_by_ordinary_requests(self):
        for text in ("don't start a new map", 'take me to the map', 'what is in front of me', 'stop', 'remember this place as new map', 'take me to the kitchen', 'use the map to find the chair',
                     'take me to the house', 'open the door', 'go to the chair'):
            with self.subTest(text):
                self.assertEqual(classify(text, maps=self.MAPS).use_map, '')
        self.assertEqual(classify('take me to the kitchen', maps=self.MAPS).target, 'kitchen')

    def test_no_map_change_before_navigation_has_sent_its_maps(self):
        for text in ('start a new map', 'switch to the house map'):
            decision = classify(text)
            self.assertEqual((decision.use_map, decision.reply), ('', "I can't change the map, navigation is not running."))

    def test_a_map_change_ends_a_trip_but_not_manual_mode(self):
        for request in ('pete start a new map called office', 'pete switch to the lab map'):
            for before, mode, stop in (('follow me', Mode.IDLE, True), ('take me to the chair', Mode.IDLE, True), ('manual mode', Mode.MANUAL, False), ('stop', Mode.IDLE, False)):
                with self.subTest(f'{before}, {request}'):
                    bot = Middleman()
                    bot.set_maps(self.MAPS)
                    bot.handle(before)
                    decision = bot.handle(request)
                    self.assertEqual((bot.mode, decision.stop, bool(decision.use_map)), (mode, stop, True))
                    self.assertTrue(decision.reply.startswith(('Starting', 'Switching')))

    def test_remember_this_place_needs_a_usable_name(self):
        self.assertIn('call this place', classify('pete remember this as well').reply)
        self.assertEqual(classify('pete remember this place as stop').save_place, '')
        self.assertIn("can't call a place", classify('pete remember this place as stop').reply)
        self.assertEqual(classify('pete remember my location as the lab').save_place, 'lab')
        self.assertEqual(classify('pete save here as the lab and then take me home').reply, 'One at a time.')

    def test_forget_this_place_forgets_the_one_the_robot_is_at(self):
        for text in ('forget this place', 'pete forget this place', 'Pete, forget this location.', 'forget here',
                     'delete this spot', 'remove my current location', 'forget where i am', 'please forget this place'):
            with self.subTest(text):
                decision = classify(text)
                self.assertEqual((decision.mode, decision.forget_place, decision.save_place), (None, middleman.HERE, ''))
                self.assertEqual(decision.reply, 'Forgetting this place.')

    def test_forget_a_place_by_name(self):
        bot = Middleman()
        bot.set_saved_places(['balcony', 'study'])
        for text, name in (('forget the balcony', 'balcony'), ('pete forget about the study', 'study'),
                           ('forget the place called the balcony', 'balcony'), ('delete the location named study', 'study'),
                           ('delete the balcony', 'balcony')):
            with self.subTest(text):
                decision = bot.handle(text)
                self.assertEqual((decision.mode, decision.forget_place), (None, name))
                self.assertEqual(decision.reply, f'Forgetting {name}.')
        self.assertEqual(bot.mode, Mode.IDLE)

    def test_forget_an_unknown_place_says_so_without_asking_navigation(self):
        for text in ('forget the attic', 'forget the place called the attic'):
            with self.subTest(text):
                decision = classify(text)
                self.assertEqual((decision.mode, decision.forget_place), (None, ''))
                self.assertEqual(decision.reply, "I don't have a saved place called attic.")

    def test_forget_a_catalog_place_that_was_never_saved_is_turned_down(self):
        bot = Middleman()
        bot.set_saved_places(['balcony'])
        decision = bot.handle('forget the bathroom')  # in catalog.py, but navigation never saved it
        self.assertEqual((decision.forget_place, decision.reply), ('', "I don't have a saved place called bathroom."))
        bot.set_saved_places(['balcony', 'bathroom'])  # saved by voice under the same name: now it can go
        self.assertEqual(bot.handle('forget the bathroom').forget_place, 'bathroom')

    def test_forget_here_picks_the_nearest_saved_place(self):
        places = {'kitchen': (1.2, 2.0), 'study': (1.0, 5.0), 'balcony': (9.0, 9.5)}
        self.assertEqual(middleman.forget_here((1.0, 2.0), places), ('kitchen', 'Forgetting kitchen.'))
        self.assertEqual(middleman.forget_here((1.0, 4.0), places), ('study', 'Forgetting study.'))
        self.assertEqual(middleman.forget_here((1.0, 0.0), places),
                         ('', "There's no saved place here. The nearest is kitchen, 2 metres away."))
        self.assertEqual(middleman.forget_here((1.0, 2.0), {}), ('', "I don't have any saved places."))
        self.assertEqual(middleman.forget_here(None, places)[0], '')
        self.assertIn("don't know where I am", middleman.forget_here(None, places)[1])

    def test_forget_does_not_swallow_a_request_said_after_it(self):
        decision = classify('forget about the kitchen take me to the bathroom')
        self.assertEqual((decision.mode, decision.target, decision.forget_place), (Mode.LOCATION, 'bathroom', ''))

    def test_forget_while_on_a_trip_keeps_the_trip(self):
        bot = Middleman()
        bot.set_saved_places(['balcony'])
        bot.handle('take me to the bathroom')
        decision = bot.handle('forget the balcony')
        self.assertEqual((decision.forget_place, bot.mode, bot.current.target), ('balcony', Mode.LOCATION, 'bathroom'))

    def test_forget_is_not_set_off_by_other_requests(self):
        for text in ('forget it', 'pete forget it', 'forget about it', 'forget that', 'forget this',
                     "don't forget the balcony", 'never forget this place', 'remove the chair',
                     'take me to the kitchen', 'remember this place as the lab'):
            with self.subTest(text):
                self.assertEqual(classify(text, middleman.LOCATIONS + ['balcony']).forget_place, '')

    def test_forgetting_what_was_said_is_not_an_unknown_place(self):
        for text in ('pete forget what i said', 'pete forget the last thing', 'forget what you just heard',
                     'forget my last request', 'forget all that'):
            with self.subTest(text):
                decision = classify(text)
                self.assertTrue(decision is None or ("saved place" not in decision.reply and not decision.forget_place))
        self.assertEqual(classify('forget the attic').reply, "I don't have a saved place called attic.")  # still a place

    def test_forget_the_place_called_needs_a_name(self):
        decision = classify('forget the place called')
        self.assertEqual(decision.forget_place, '')
        self.assertIn('Which place should I forget', decision.reply)

    def test_a_place_cannot_be_saved_as_here(self):
        decision = classify('remember this place as here')
        self.assertEqual(decision.save_place, '')
        self.assertIn('call this place', decision.reply)

    def test_the_language_model_is_told_the_saved_places(self):
        import json, io
        sent = []

        def fake_urlopen(request, timeout=0):
            sent.append(json.loads(request.data))
            return io.BytesIO(json.dumps({'message': {'content': json.dumps({'match': 'balcony', 'confidence': 0.95})}}).encode())

        with mock.patch.object(middleman.llm, 'ask_cloud', return_value=None), mock.patch.object(middleman.urllib.request, 'urlopen', fake_urlopen):
            bot = Middleman(interpreter=qwen_interpreter())
            bot.set_saved_places(['balcony'])
            decision = bot.handle('pete i want some fresh air')
        body = sent[-1]
        self.assertIn('balcony', body['messages'][0]['content'])
        self.assertIn('balcony', body['format']['properties']['match']['enum'])
        self.assertEqual((decision.mode, decision.target), (Mode.LOCATION, 'balcony'))
        bot.set_saved_places([])  # forgotten: the model is no longer told about it
        with mock.patch.object(middleman.llm, 'ask_cloud', return_value=None), mock.patch.object(middleman.urllib.request, 'urlopen', fake_urlopen):
            bot.handle('pete i want some fresh air')
        self.assertNotIn('balcony', sent[-1]['messages'][0]['content'])

    def test_a_remembered_place_can_be_asked_for(self):
        bot = Middleman()
        self.assertIn("don't know", bot.handle('take me to the balcony').reply)
        bot.set_saved_places(['balcony'])  # what navigation sends back once it has saved the place
        decision = bot.handle('take me to the balcony')
        self.assertEqual((decision.mode, decision.target), (Mode.LOCATION, 'balcony'))

    def test_a_saved_place_wins_over_an_alias_and_a_forgotten_one_goes_away(self):
        bot = Middleman()
        self.assertEqual(bot.handle('take me to the lab').target, 'laboratory')
        bot.set_saved_places(['lab'])
        self.assertEqual(bot.handle('take me to the lab').target, 'lab')
        bot.set_saved_places([])
        self.assertEqual(bot.handle('take me to the lab').target, 'laboratory')

    def test_i_need_to_find_a_place_still_takes_you_there(self):
        self.assertEqual(classify('I need to find the bathroom').mode, Mode.LOCATION)

    def test_unknown_location_and_object_get_a_reply(self):
        for text, reply in (('take me to the cafeteria', "I don't know where the cafeteria is."),
                            ('take me to the piano', "I don't know where the piano is."),
                            ('take me to 12 Main Street', "I don't know where 12 main street is."),
                            ('take me to the train station', "I don't know where the train station is."),
                            ('take me home', "I don't know where home is.")):
            with self.subTest(text):
                decision = classify(text)
                self.assertIsNone(decision.mode)
                self.assertFalse(decision.forward)
                self.assertEqual(decision.reply, reply)

    def test_a_misheard_word_still_matches_but_a_different_word_does_not(self):
        self.assertEqual((classify('take me to the bathrom').mode, classify('take me to the bathrom').target), (Mode.LOCATION, 'bathroom'))
        self.assertEqual(classify('take me to the chairs').target, 'chair')
        self.assertIsNone(classify('take me to the piano').mode)
        for plural, singular in (('boxes', 'box'), ('buses', 'bus'), ('sofas', 'couch')):
            self.assertEqual(classify(f'take me to the {plural}').target, singular)

    def test_gps_needs_the_word_gps(self):
        self.assertIsNone(classify('take me to 12 Main Street').mode)
        self.assertEqual(classify('gps take me to 12 Main Street').mode, Mode.GPS)
        self.assertIn('GPS to where', classify('gps').reply)

    def test_two_requests_get_a_reply(self):
        decision = classify('take me to the chair and then the table')
        self.assertIsNone(decision.mode)
        self.assertIn('One at a time', decision.reply)

    def test_beep_only_when_there_is_no_spoken_reply(self):
        beeps = []
        bot = Middleman(on_ack=lambda: beeps.append(1))
        for text in ('take me to the bathroom', 'follow alice', 'manual mode', 'stop', 'take me to the unicorn', 'where is the cup'):
            bot.handle(text)
        self.assertEqual(beeps, [])
        described = bot.handle("what's in front of me")  # said at once ("Describing the scene."), so no beep
        self.assertEqual((described.reply, described.forward, beeps), ('Describing the scene.', "what's in front of me", []))
        bot.handle('is the light on')  # a camera question with nothing to say yet: perception answers later, so beep
        self.assertEqual(beeps, [1])

    def test_wake_word_required(self):
        self.assertIsNone(classify('follow alice', require_wake_word=True))
        self.assertEqual(classify('hey pete follow alice', require_wake_word=True).mode, Mode.FOLLOW)
    def test_saved_home(self):
        saved = {'home': (Mode.GPS, '12 main street')}
        for text in ('take me home', 'take me to home', 'go home'):
            with self.subTest(text):
                decision = classify(text, saved=saved)
                self.assertEqual((decision.mode, decision.target), (Mode.GPS, '12 main street'))

    def test_empty(self):
        self.assertIsNone(classify('  '))
        self.assertIsNone(classify('pete'))


class MiddlemanTest(unittest.TestCase):
    def test_modes_change_and_stop_returns_to_idle(self):
        bot = Middleman()
        bot.handle('follow alice')
        self.assertEqual(bot.mode, Mode.FOLLOW)
        bot.handle('stop')
        self.assertEqual(bot.mode, Mode.IDLE)

    def test_manual_mode_until_stop(self):
        bot = Middleman()
        bot.handle('pete enter manual mode')
        self.assertEqual(bot.mode, Mode.MANUAL)
        bot.handle("what's in front of me")
        self.assertEqual(bot.mode, Mode.MANUAL)
        bot.handle('stop')
        self.assertEqual(bot.mode, Mode.IDLE)

    def test_exit_phrases_leave_manual_and_follow(self):
        for enter, leave, reply in (('manual mode', 'exit manual mode', 'Manual mode off'), ('follow alice', 'stop following', 'Stopped following'), ('follow alice', 'leave follow mode', 'Stopped following'), ('manual mode', 'stop', 'Manual mode off')):
            with self.subTest(enter + ' / ' + leave):
                bot = Middleman()
                bot.handle(enter)
                decision = bot.handle(leave)
                self.assertTrue(decision.stop)
                self.assertEqual(bot.mode, Mode.IDLE)
                self.assertIn(reply, decision.reply)

    def test_exit_manual_mode_does_not_start_manual_mode(self):
        self.assertTrue(classify('exit manual mode').stop)
        self.assertEqual(classify('manual mode').mode, Mode.MANUAL)

    def test_a_goal_mode_ends_when_the_robot_arrives(self):
        bot = Middleman()
        bot.handle('take me to the bathroom')
        self.assertEqual(bot.mode, Mode.LOCATION)
        bot.finish()
        self.assertEqual(bot.mode, Mode.IDLE)

    def test_unknown_and_perception_keep_current_mode(self):
        bot = Middleman()
        bot.handle('follow alice')
        bot.handle('take me to the cafeteria')
        bot.handle("what's in front of me")
        self.assertEqual(bot.mode, Mode.FOLLOW)

    def test_failed_guide_falls_back_to_a_stored_location(self):
        bot = Middleman()
        bot.handle('take me to the sink')
        self.assertEqual(bot.mode, Mode.OBJECT)
        decision = bot.fail()
        self.assertEqual((decision.mode, decision.target), (Mode.LOCATION, 'kitchen'))

    def test_object_not_found_is_spoken_and_goes_idle(self):
        bot = Middleman()
        bot.handle('take me to the chair')
        decision = bot.not_found('chair')
        self.assertIsNone(decision.mode)
        self.assertEqual(decision.reply, "I couldn't find the chair.")
        self.assertEqual(bot.mode, Mode.IDLE)

    def test_object_not_found_uses_a_stored_location_when_there_is_one(self):
        bot = Middleman()
        bot.handle('take me to the sink')
        decision = bot.not_found('sink')
        self.assertEqual((decision.mode, decision.target), (Mode.LOCATION, 'kitchen'))
        self.assertIn("No sink", decision.reply)

    def test_object_not_found_about_something_else_is_ignored(self):
        bot = Middleman()
        bot.handle('take me to the chair')
        self.assertIsNone(bot.not_found('cup'))  # a late report about an earlier search
        self.assertEqual(bot.mode, Mode.OBJECT)
        bot.handle('stop')
        self.assertIsNone(bot.not_found('chair'))  # nothing is being searched for any more

    def test_the_wake_word_can_come_after_the_request(self):
        for text, mode, target in (('Take me to the bathroom. Pete.', Mode.LOCATION, 'bathroom'),
                                   ('follow me, Pete', Mode.FOLLOW, ''), ('stop, Pete.', Mode.IDLE, '')):
            with self.subTest(text):
                decision = classify(text)
                self.assertEqual((decision.mode, decision.target), (mode, target))

    def test_a_greeting_and_the_name_alone_is_nothing_to_act_on(self):
        for text in ('Hello, Pete.', 'Hey Pete.', 'Pete.'):
            with self.subTest(text):
                self.assertIsNone(classify(text))

    def test_follow_follow_is_not_a_name(self):
        decision = classify('Pete, follow, follow.')
        self.assertEqual((decision.mode, decision.target, decision.reply), (Mode.FOLLOW, '', 'Following.'))

    def test_following_mode_phrases_never_extract_a_person_name(self):
        for text in ('hey pete go into person following mode', 'pete person following mode',
                     'pete enter following mode', 'pete follow mode', 'pete start following',
                     'pete follow Alice', 'pete follow the person named Alice'):
            with self.subTest(text):
                decision = classify(text)
                self.assertEqual((decision.mode, decision.target, decision.reply),
                                 (Mode.FOLLOW, '', 'Following.'))
                self.assertFalse(decision.stop)

    def test_follow_decision_ignores_a_model_supplied_target(self):
        decision = middleman.decision_from_mode('follow', 'alice', 'follow mode', middleman.LOCATIONS, {})
        self.assertEqual((decision.mode, decision.target, decision.reply),
                         (Mode.FOLLOW, '', 'Following.'))

    def test_names_whisper_writes_for_pret_and_the_library(self):
        for text, place in (('go to press', 'pret'), ('go to Abdu-Salam Library', 'abdus salam library'),
                            ('take me to the library', 'abdus salam library'), ('take me to the scampton building', 'skempton building')):
            with self.subTest(text):
                self.assertEqual(classify(text).target, place)

    def test_the_language_model_is_only_asked_when_the_rules_do_not_understand(self):
        asked = []

        def fake(text, minimum=0.7):
            asked.append(text)
            return middleman.Decision(Mode.LOCATION, 'goto', 'pret', text, reply='Going to the pret.')
        self.assertEqual(classify('pete I am hungry', interpreter=fake).target, 'pret')
        self.assertEqual(asked, ['i am hungry'])
        for text in ('pete follow me', 'pete stop', 'pete help', 'pete take me to the bathroom', 'pete where is the cup', 'pete what is in front of me'):
            classify(text, interpreter=fake)
        self.assertEqual(asked, ['i am hungry'])  # none of those reached it

    def test_one_unfamiliar_word_is_refused_not_guessed_by_meaning(self):
        asked = []

        def fake(text, minimum=0.7):
            asked.append(text)
            return middleman.Decision(Mode.LOCATION, 'goto', 'prayer room', text, reply='Going to the prayer room.')
        self.assertEqual(classify('pete go to prud', interpreter=fake).reply, "I don't know where the prud is.")
        self.assertEqual(asked, [])  # a mis-heard name is not sent to the language model
        self.assertEqual(classify('pete bring me to the place with the books', interpreter=fake).target, 'prayer room')
        self.assertEqual(len(asked), 1)  # a description is

    def test_an_unknown_place_stays_refused_when_the_language_model_is_not_sure(self):
        self.assertIn("I don't know where", classify("pete take me to the dean's office", interpreter=lambda text, minimum=0.7: None).reply)

    def test_asking_what_is_around_is_sent_to_perception_as_a_description(self):
        for text in ('what is the scene in front of me', 'describe the scene around me', 'what is around me', 'what is the scene near me',
                     'describe the scene', 'what do you see', 'describe my surroundings', 'what is nearby', "what's the scenery", 'look around'):
            with self.subTest(text):
                decision = classify('pete ' + text)
                self.assertTrue(decision.forward)
                self.assertTrue(middleman.DESCRIBE.search(decision.forward))

    def test_a_search_is_not_taken_for_a_description(self):
        for text in ('where is the chair', 'is there a chair in front of me', 'do you see my keys', 'find my keys'):
            with self.subTest(text):
                decision = classify('pete ' + text)
                self.assertFalse(decision.forward)
                self.assertTrue(decision.reply)

    def test_vague_requests_reach_the_language_model_but_commands_and_descriptions_do_not(self):
        asked = []

        def fake(text, minimum=0.7):
            asked.append(text)
            return middleman.Decision(Mode.LOCATION, 'goto', 'pret', text, reply='Going to the pret.')
        for text in ("I'm hungry", 'get me a coffee', 'can you get me something to eat', "I'd like something to drink", 'I want a coffee'):
            with self.subTest(text):
                self.assertEqual(classify('pete ' + text, interpreter=fake).target, 'pret')
        self.assertEqual(len(asked), 5)
        for text in ("what's around me", 'what do you see', 'follow me', 'stop', 'help', 'take me to the bathroom', 'where is the cup'):
            classify('pete ' + text, interpreter=fake)
        self.assertEqual(len(asked), 5)  # none of those was sent to it

    def test_failed_guide_without_fallback_goes_idle(self):
        bot = Middleman()
        bot.handle('take me to the chair')
        self.assertIsNone(bot.fail())
        self.assertEqual(bot.mode, Mode.IDLE)


if __name__ == '__main__':
    unittest.main()
